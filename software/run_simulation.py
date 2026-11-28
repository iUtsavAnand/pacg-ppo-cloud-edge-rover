import sys


def median5(raw, count):
    if count == 0:
        return -127.0
    sorted_raw = sorted(raw[:count])
    if count % 2 == 1:
        return float(sorted_raw[count // 2])
    else:
        return float(sorted_raw[count // 2 - 1] + sorted_raw[count // 2]) / 2.0


class BLEFilterState:
    def __init__(self):
        self.raw = [0] * 5
        self.count = 0
        self.writeIndex = 0
        self.medianDbm = -127.0
        self.emaDbm = -127.0
        self.initialized = False
        self.validSamples = 0
        self.lastSeenMs = 0


def updateBLEFilter(f, rssi, nowMs):
    f.raw[f.writeIndex] = rssi
    f.writeIndex = (f.writeIndex + 1) % 5
    if f.count < 5:
        f.count += 1
    f.medianDbm = median5(f.raw, f.count)
    if not f.initialized:
        f.emaDbm = f.medianDbm
        f.initialized = True
    else:
        f.emaDbm += 0.3 * (f.medianDbm - f.emaDbm)
    f.validSamples += 1
    f.lastSeenMs = nowMs


class Simulator:
    def __init__(self):
        self.f_android = BLEFilterState()
        self.f_windows = BLEFilterState()
        self.biasDb = 0.0
        self.g_bleMotion = "STOP"
        self.g_blePendingMotion = "TOWARD_ANDROID"
        self.g_bleAndroidEndpointArmed = True
        self.g_bleWindowsEndpointArmed = True
        self.g_bleAndroidEndpointCount = 0
        self.g_bleWindowsEndpointCount = 0
        self.g_bleDwellUntilMs = 0
        self.nowMs = 0

    def bleBothAnchorsFresh(self):
        androidAge = (
            self.nowMs - self.f_android.lastSeenMs
            if self.f_android.initialized
            else 9999999
        )
        windowsAge = (
            self.nowMs - self.f_windows.lastSeenMs
            if self.f_windows.initialized
            else 9999999
        )
        diffDb = self.f_android.emaDbm - self.f_windows.emaDbm - self.biasDb

        ready = (
            self.f_android.initialized
            and self.f_windows.initialized
            and self.f_android.count >= 5
            and self.f_windows.count >= 5
            and androidAge <= 2000
            and windowsAge <= 2000
        )
        return ready, diffDb

    def updateBLEShuttleState(self):
        ready, diffDb = self.bleBothAnchorsFresh()

        if not ready:
            return
        if self.nowMs < self.g_bleDwellUntilMs:
            return

        if self.g_bleMotion == "STOP":
            self.g_bleMotion = self.g_blePendingMotion
            self.g_bleAndroidEndpointCount = 0
            self.g_bleWindowsEndpointCount = 0

        if self.g_bleMotion == "TOWARD_ANDROID":
            if not self.g_bleAndroidEndpointArmed and diffDb <= 3.0:
                self.g_bleAndroidEndpointArmed = True

            if self.g_bleAndroidEndpointArmed and diffDb >= 10.0:
                self.g_bleAndroidEndpointCount += 1
            else:
                self.g_bleAndroidEndpointCount = 0

            if self.g_bleAndroidEndpointArmed and self.g_bleAndroidEndpointCount >= 4:
                self.g_bleMotion = "STOP"
                self.g_blePendingMotion = "TOWARD_WINDOWS"
                self.g_bleDwellUntilMs = self.nowMs + 700
                self.g_bleAndroidEndpointArmed = False
                self.g_bleAndroidEndpointCount = 0
                self.g_bleWindowsEndpointCount = 0

        elif self.g_bleMotion == "TOWARD_WINDOWS":
            if not self.g_bleWindowsEndpointArmed and diffDb >= -3.0:
                self.g_bleWindowsEndpointArmed = True

            if self.g_bleWindowsEndpointArmed and diffDb <= -10.0:
                self.g_bleWindowsEndpointCount += 1
            else:
                self.g_bleWindowsEndpointCount = 0

            if self.g_bleWindowsEndpointArmed and self.g_bleWindowsEndpointCount >= 4:
                self.g_bleMotion = "STOP"
                self.g_blePendingMotion = "TOWARD_ANDROID"
                self.g_bleDwellUntilMs = self.nowMs + 700
                self.g_bleWindowsEndpointArmed = False
                self.g_bleWindowsEndpointCount = 0
                self.g_bleAndroidEndpointCount = 0


def run_test(name, android_rssi_seq, windows_rssi_seq, packet_rate_hz=10):
    sim = Simulator()
    # calibrate 5 seconds
    # Assuming -60 for both
    for _ in range(50):
        updateBLEFilter(sim.f_android, -60, sim.nowMs)
        updateBLEFilter(sim.f_windows, -60, sim.nowMs)
        sim.nowMs += 100

    sim.biasDb = sim.f_android.emaDbm - sim.f_windows.emaDbm

    # Run loop at 20Hz (50ms)
    a_idx, w_idx = 0, 0
    motion_history = []

    for cycle in range(200):  # 10 seconds
        if cycle % (20 // packet_rate_hz) == 0:
            if a_idx < len(android_rssi_seq):
                updateBLEFilter(sim.f_android, android_rssi_seq[a_idx], sim.nowMs)
                a_idx += 1
            if w_idx < len(windows_rssi_seq):
                updateBLEFilter(sim.f_windows, windows_rssi_seq[w_idx], sim.nowMs)
                w_idx += 1

        sim.updateBLEShuttleState()
        motion_history.append(sim.g_bleMotion)
        sim.nowMs += 50

    print(
        f"Test: {name} => Final Motion: {motion_history[-1]} | Transitions: {len(set(motion_history))}"
    )


run_test("Normal movement toward Android", [-50] * 50, [-70] * 50)
run_test("Rapid alternating around threshold", [-50, -65] * 25, [-70, -65] * 25)
