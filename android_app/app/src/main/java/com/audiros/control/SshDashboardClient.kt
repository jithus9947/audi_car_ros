package com.audiros.control

import android.content.Context
import android.util.Base64
import androidx.security.crypto.EncryptedSharedPreferences
import androidx.security.crypto.MasterKey
import com.jcraft.jsch.JSch
import com.jcraft.jsch.ChannelExec
import com.jcraft.jsch.JSchException
import com.jcraft.jsch.Session
import okhttp3.MediaType.Companion.toMediaType
import okhttp3.Call
import okhttp3.OkHttpClient
import okhttp3.Request
import okhttp3.RequestBody.Companion.toRequestBody
import org.json.JSONObject
import java.io.File
import java.io.IOException
import java.security.MessageDigest
import java.util.concurrent.TimeUnit
import kotlinx.coroutines.*

data class ConnectionConfig(val host: String, val port: Int, val user: String, val password: String, val knownHostLines: String)
data class VerifiedHostKey(val hosts: String, val algorithm: String, val sha256Fingerprint: String)
data class SavedConnectionProfile(val host: String = "", val port: Int = 22, val user: String = "", val knownHostLines: String = "", val password: String = "")

class DashboardApiException(val statusCode: Int, val apiCode: String?, override val message: String, val payload: JSONObject) : IllegalStateException(message)
class DashboardTransportException(val stage: String, override val message: String, cause: Throwable? = null) :
    IllegalStateException(message, cause)

private val supportedKnownHostAlgorithms = setOf("ssh-ed25519", "ecdsa-sha2-nistp256", "ecdsa-sha2-nistp384", "ecdsa-sha2-nistp521", "ssh-rsa", "rsa-sha2-256", "rsa-sha2-512")
private val hostKeyPreference = listOf(
    "ecdsa-sha2-nistp256", "ecdsa-sha2-nistp384", "ecdsa-sha2-nistp521",
    "rsa-sha2-512", "rsa-sha2-256", "ssh-rsa", "ssh-ed25519",
)
fun parseVerifiedKnownHosts(text: String): List<VerifiedHostKey> {
    val result = mutableListOf<VerifiedHostKey>()
    text.lineSequence().forEachIndexed { index, raw ->
        val line = raw.trim(); if (line.isEmpty() || line.startsWith("#")) return@forEachIndexed
        val fields = line.split(Regex("\\s+"))
        require(fields.size >= 3 && !fields[0].startsWith("@")) { "known_hosts line ${index + 1} must be: host[,alias] algorithm base64-key" }
        require(fields[1] in supportedKnownHostAlgorithms) { "known_hosts line ${index + 1} uses unsupported key type '${fields[1]}'. Use verified ED25519, ECDSA, or RSA entries." }
        val rawKey = try { Base64.decode(fields[2], Base64.DEFAULT) } catch (_: IllegalArgumentException) { throw IllegalArgumentException("known_hosts line ${index + 1} contains invalid Base64 key data.") }
        require(rawKey.size >= 16) { "known_hosts line ${index + 1} contains an invalid key." }
        result += VerifiedHostKey(fields[0], fields[1], "SHA256:" + Base64.encodeToString(MessageDigest.getInstance("SHA-256").digest(rawKey), Base64.NO_WRAP or Base64.NO_PADDING))
    }
    require(result.isNotEmpty()) { "Paste at least one independently verified OpenSSH known_hosts entry." }
    return result
}
fun normalizedKnownHosts(text: String): String { parseVerifiedKnownHosts(text); return text.lineSequence().map { it.trim() }.filter { it.isNotEmpty() && !it.startsWith("#") }.joinToString("\n") { it.split(Regex("\\s+")).take(3).joinToString(" ") } + "\n" }
private fun verifiedHostKeyAlgorithms(config: ConnectionConfig): String? {
    val host = config.host.trim()
    val matchingHosts = if (config.port == 22) setOf(host) else setOf("[$host]:${config.port}")
    val verified = parseVerifiedKnownHosts(config.knownHostLines)
        .filter { entry -> entry.hosts.split(',').any { it in matchingHosts } }
        .map { it.algorithm }
        .toSet()
    return hostKeyPreference.filter { it in verified }.takeIf { it.isNotEmpty() }?.joinToString(",")
}

@Suppress("DEPRECATION")
class ConnectionProfileStore(context: Context) {
    private val preferences = EncryptedSharedPreferences.create(context, "audi_verified_ssh_profile", MasterKey.Builder(context).setKeyScheme(MasterKey.KeyScheme.AES256_GCM).build(), EncryptedSharedPreferences.PrefKeyEncryptionScheme.AES256_SIV, EncryptedSharedPreferences.PrefValueEncryptionScheme.AES256_GCM)
    fun load() = SavedConnectionProfile(preferences.getString("host", "").orEmpty(), preferences.getInt("port", 22), preferences.getString("user", "").orEmpty(), preferences.getString("known_hosts", "").orEmpty(), preferences.getString("password", "").orEmpty())
    fun saveVerified(config: ConnectionConfig, savePassword: Boolean) { preferences.edit().putString("host", config.host.trim()).putInt("port", config.port).putString("user", config.user.trim()).putString("known_hosts", normalizedKnownHosts(config.knownHostLines)).apply { if (savePassword) putString("password", config.password) else remove("password") }.apply() }
}

/** SSH tunnel to Jetson localhost dashboard only. Strict host verification remains mandatory. */
class SshDashboardClient(private val filesDir: File) {
    private var session: Session? = null
    private var localPort: Int = -1
    private val motionCallLock = Any()
    private var activeMotionCall: Call? = null
    private val http = OkHttpClient.Builder().connectTimeout(5, TimeUnit.SECONDS).readTimeout(5, TimeUnit.SECONDS).build()
    @Synchronized fun connect(config: ConnectionConfig) {
        disconnect(); require(config.host.isNotBlank()) { "Jetson IP address or hostname is required." }; require(config.user.isNotBlank()) { "SSH username is required." }; require(config.password.isNotEmpty()) { "SSH password is required. This client does not load private-key files." }; require(config.port in 1..65535) { "SSH port must be between 1 and 65535." }
        File(filesDir, "known_hosts").apply { writeText(normalizedKnownHosts(config.knownHostLines)) }.also { knownHosts ->
            val jsch = JSch().apply { setKnownHosts(knownHosts.absolutePath) }
            try {
                val verifiedAlgorithms = verifiedHostKeyAlgorithms(config)
                val next = jsch.getSession(config.user.trim(), config.host.trim(), config.port).apply {
                    setPassword(config.password)
                    setConfig("StrictHostKeyChecking", "yes")
                    // The app has no private-key file UI. Do not advertise public-key authentication
                    // before password authentication, which caused misleading publickey,password failures.
                    setConfig("PreferredAuthentications", "password,keyboard-interactive")
                    // Negotiate only host-key types the operator supplied for this endpoint.
                    // ECDSA is preferred when it is also independently verified and known to work.
                    verifiedAlgorithms?.let { setConfig("server_host_key", it) }
                    connect(8_000)
                }
                localPort = next.setPortForwardingL(0, "127.0.0.1", 8088); session = next
            } catch (error: Exception) { disconnect(); throw IllegalStateException(connectionError(error, verifiedHostKeyAlgorithms(config)), error) }
        }
    }
    @Synchronized fun disconnect() { cancelMotionRequests(); runCatching { session?.disconnect() }; session = null; localPort = -1 }
    fun connected() = session?.isConnected == true && localPort > 0
    /**
     * Reuses the authenticated session; no new credentials, API, or permissive host checking.
     * The remote supervisor rolls back via controller-stop on heartbeat loss before commit.
     */
    suspend fun recoverController(
        supervisor: String,
        onProgress: (String) -> Unit,
        verifyReadyAndNeutral: suspend () -> Unit,
    ) = coroutineScope {
        val ssh = session ?: error("SSH is disconnected; connect before recovery.")
        check(ssh.isConnected) { "SSH session is not connected." }
        val channel = ssh.openChannel("exec") as ChannelExec
        // Only a packaged script is encoded; never interpolate credentials or user shell input.
        val encoded = Base64.encodeToString(supervisor.toByteArray(Charsets.UTF_8), Base64.NO_WRAP)
        channel.setCommand("python3 -u -c \"import base64; exec(base64.b64decode('$encoded'))\" 2>&1")
        channel.setPty(false)
        val input = channel.inputStream
        val output = channel.outputStream
        val writeLock = Any()
        fun message(value: String) = synchronized(writeLock) {
            output.write("$value\n".toByteArray(Charsets.US_ASCII))
            output.flush()
        }
        var heartbeat: Job? = null
        val tail = StringBuilder()
        try {
            ensureActive()
            channel.connect(8_000)
            ensureActive()
            heartbeat = launch(Dispatchers.IO) {
                while (isActive) {
                    try {
                        message("PING")
                    } catch (_: IOException) {
                        // Let the reader report the remote exit code and diagnostic output.
                        return@launch
                    }
                    delay(500)
                }
            }
            var readySeen = false
            val line = StringBuilder()
            val deadline = System.nanoTime() + TimeUnit.SECONDS.toNanos(180)
            while (true) {
                ensureActive()
                check(ssh.isConnected) { "SSH disconnected during recovery; keep propulsion OFF." }
                check(System.nanoTime() < deadline) { "Recovery deadline expired; keep propulsion OFF." }
                while (input.available() > 0) {
                    val char = input.read().toChar()
                    if (char == '\n') {
                        val text = line.toString().trim(); line.setLength(0)
                        if (text.isNotEmpty()) {
                            tail.appendLine(text)
                            if (tail.length > 6000) tail.delete(0, tail.length - 6000)
                            if (text == "ANDROID_RECOVERY_READY_FOR_NEUTRAL") {
                                check(!readySeen) { "Unexpected duplicate recovery handshake." }
                                readySeen = true
                                verifyReadyAndNeutral()
                                ensureActive()
                                heartbeat?.cancelAndJoin()
                                message("COMMIT")
                            } else onProgress(text)
                        }
                    } else if (line.length < 2000) line.append(char)
                }
                if (channel.isClosed && input.available() == 0) break
                delay(50)
            }
            check(channel.exitStatus == 0 && readySeen) {
                "SSH recovery exited ${channel.exitStatus}:\n$tail"
            }
        } finally {
            heartbeat?.cancel()
            // EOF before COMMIT triggers remote graceful cleanup, even if the app disappears.
            runCatching { output.close() }
            channel.disconnect()
        }
    }
    fun getStatus(): JSONObject = request("GET", "/api/status", null)
    fun post(path: String, body: JSONObject = JSONObject()): JSONObject = request("POST", path, body)
    /** Motion requests fail fast rather than accumulating behind a delayed tunnel request. */
    fun postMotion(path: String, body: JSONObject): JSONObject = request("POST", path, body, 150, motion = true)
    /** Neutral and E-stop bypass the normal motion queue at the caller. */
    fun postSafety(path: String): JSONObject {
        cancelMotionRequests()
        return request("POST", path, JSONObject(), 750)
    }
    fun cancelMotionRequests() = synchronized(motionCallLock) {
        activeMotionCall?.cancel()
        activeMotionCall = null
    }
    private fun request(method: String, path: String, body: JSONObject?, callTimeoutMs: Long? = null, motion: Boolean = false): JSONObject {
        if (!connected()) throw DashboardTransportException(
            "ssh", "SSH session or local port forward is not connected."
        )
        val builder = Request.Builder().url("http://127.0.0.1:$localPort$path")
        if (method == "POST") builder.post((body ?: JSONObject()).toString().toRequestBody("application/json".toMediaType()))
        var motionCall: Call? = null
        try {
            val requestClient = callTimeoutMs?.let { http.newBuilder().callTimeout(it, TimeUnit.MILLISECONDS).build() } ?: http
            val call = requestClient.newCall(builder.build())
            if (motion) synchronized(motionCallLock) { motionCall = call; activeMotionCall = call }
            call.execute().use { response ->
                val content = response.body?.string().orEmpty(); val payload = runCatching { JSONObject(content.ifBlank { "{}" }) }.getOrDefault(JSONObject())
                if (!response.isSuccessful) throw DashboardApiException(response.code, payload.optString("code").ifBlank { null }, payload.optString("error").ifBlank { "Dashboard HTTP ${response.code}" }, payload)
                return payload
            }
        } catch (error: DashboardApiException) {
            throw error
        } catch (error: IOException) {
            throw DashboardTransportException(
                "tunnel",
                "Local SSH port-forward/dashboard transport failed: ${error.message ?: error.javaClass.simpleName}",
                error
            )
        } finally {
            if (motion) synchronized(motionCallLock) {
                if (activeMotionCall === motionCall) activeMotionCall = null
            }
        }
    }
    private fun connectionError(error: Exception, verifiedAlgorithms: String?): String {
        val raw = (error as? JSchException)?.message ?: error.message ?: error.javaClass.simpleName
        return when {
            raw.contains("reject HostKey", true) || raw.contains("HostKey has been changed", true) -> {
                if (verifiedAlgorithms == "ssh-ed25519") {
                    "ED25519 host key rejected. The maintained SSH library supports ED25519, so strict verification found no exact match for the server key. Recheck the current Jetson ED25519 SHA-256 fingerprint and use '[host]:port' only for a non-default SSH port. ECDSA remains accepted only when its separately verified entry is supplied."
                } else {
                    "Host key rejected. Strict verification is active: confirm the IP/port matches the verified entry and compare its SHA-256 fingerprint."
                }
            }
            raw.contains("Algorithm negotiation fail", true) -> "No compatible SSH host-key algorithm. The app accepts verified ED25519, ECDSA, and RSA keys. Server detail: $raw"
            raw.contains("Auth fail", true) -> "SSH password authentication failed after host-key verification. Re-enter the current username and password; save it only if desired. Server detail: $raw"
            else -> "SSH connection failed: $raw"
        }
    }
}
