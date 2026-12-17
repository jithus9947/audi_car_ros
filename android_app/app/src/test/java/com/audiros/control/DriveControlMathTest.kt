package com.audiros.control

import org.junit.Assert.assertEquals
import org.junit.Test

class DriveControlMathTest {
    @Test
    fun throttleTrackMapsTopCentreAndBottomToSignedDynamicLimit() {
        val height = 300f
        val handleHeight = 44f
        val limit = 15f
        val topCentre = height * .08f + handleHeight / 2f
        val centre = height / 2f
        val bottomCentre = height * .92f - handleHeight / 2f

        assertEquals(limit, throttleFromPoint(topCentre, height, limit, handleHeight), .001f)
        assertEquals(0f, throttleFromPoint(centre, height, limit, handleHeight), .001f)
        assertEquals(-limit, throttleFromPoint(bottomCentre, height, limit, handleHeight), .001f)
    }

    @Test
    fun steeringRetainsBothSignedDirections() {
        assertEquals(-100f, steeringFromPoint(0f, 400f, 100f), .001f)
        assertEquals(0f, steeringFromPoint(200f, 400f, 100f), .001f)
        assertEquals(100f, steeringFromPoint(400f, 400f, 100f), .001f)
    }

    @Test
    fun throttleRampIsSignedAndRequiresZeroForReversal() {
        assertEquals(2f, throttleRampStep(1f, 15f, 1f, false), .001f)
        assertEquals(-2f, throttleRampStep(-1f, -15f, 1f, false), .001f)
        assertEquals(0f, throttleRampStep(1f, -15f, 1f, true), .001f)
        assertEquals(-1f, throttleRampStep(0f, -15f, 1f, false), .001f)
    }

    @Test
    fun independentAxisUpdatesPreserveEverySignedDriveCombinationAndReleaseOnlyOneAxis() {
        val initial = DriveInput()
        val forwardLeft = mergeDriveInput(initial, throttle = 10f, steering = -30f, throttleLimit = 15f, steeringLimit = 100f, throttleLocked = false)
        val forwardRight = mergeDriveInput(initial, throttle = 10f, steering = 30f, throttleLimit = 15f, steeringLimit = 100f, throttleLocked = false)
        val reverseLeft = mergeDriveInput(initial, throttle = -10f, steering = -30f, throttleLimit = 15f, steeringLimit = 100f, throttleLocked = false)
        val reverseRight = mergeDriveInput(initial, throttle = -10f, steering = 30f, throttleLimit = 15f, steeringLimit = 100f, throttleLocked = false)

        assertEquals(DriveInput(10f, -30f), forwardLeft)
        assertEquals(DriveInput(10f, 30f), forwardRight)
        assertEquals(DriveInput(-10f, -30f), reverseLeft)
        assertEquals(DriveInput(-10f, 30f), reverseRight)
        assertEquals(DriveInput(0f, -30f), mergeDriveInput(forwardLeft, throttle = 0f, throttleLimit = 15f, steeringLimit = 100f, throttleLocked = false))
        assertEquals(DriveInput(10f, 0f), mergeDriveInput(forwardLeft, steering = 0f, throttleLimit = 15f, steeringLimit = 100f, throttleLocked = false))
        assertEquals(DriveInput(0f, 0f), mergeDriveInput(DriveInput(0f, -30f), steering = 0f, throttleLimit = 15f, steeringLimit = 100f, throttleLocked = false))
    }
}
