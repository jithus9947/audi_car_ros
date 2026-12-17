# Encoder calibration: COMPLETED and APPROVED 2026-12-16 (user): tach_counts_per_revolution = 60 (unchanged)
Method: 5 user-counted revolutions per run, car on stand, propulsion isolated; net = forward(dir0) - reverse(dir1).
Direction: 0 = forward, 1 = reverse (confirmed). Stationary: 0 counts / 73 s. Free wheel moved <= +/-2 counts (differential OK).
Confirmed runs (net counts -> counts/rev):
- Left fwd: 302, 299, 300 -> 60.07.  Left rev: 291, 299, 304 -> 59.6.
- Right fwd: 304, 290, 288 -> 58.8.  Right rev: 291, 296 (step 16), 297 (step 17 slow) -> 58.9.
- All 12: 59.35 +/- 1.12 counts/rev (1.9 %). 60 kept: 1.1 % difference is inside the spread.
Excluded: step 17 first attempt 364 (fast turn; suspected coast-down after release). Earlier unconfirmed-turn runs not used.
Raw data: encoder_cal.csv (time,side,tach,dir), tools/enc_rec.py, tools/enc_mark.py. Next: floor roll-out for circumference.
