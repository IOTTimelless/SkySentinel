import QtQuick

QtObject {
    // Dark Industrial HUD Palette
    readonly property color bgBase: "#0E131A"
    readonly property color bgPanel: "#D9161E29"
    readonly property color bgCard: "#E61E293B"
    readonly property color borderSubtle: "#334155"
    readonly property color textPrimary: "#F1F5F9"
    readonly property color textSecondary: "#94A3B8"
    readonly property color accentCyan: "#38BDF8"
    readonly property color accentBlue: "#0EA5E9"

    // Mode Badge Colors (High Contrast)
    readonly property color modeObserveOnly: "#2563EB"   // Read-only Blue
    readonly property color modeKinematic: "#D97706"     // Simulation Amber
    readonly property color modeSitlControl: "#DC2626"   // SITL Control Red
    readonly property color modeOffline: "#475569"       // Offline Slate

    // Status Colors
    readonly property color statusOk: "#22C55E"
    readonly property color statusWarn: "#F59E0B"
    readonly property color statusDanger: "#EF4444"
    readonly property color gtMagenta: "#E879F9"

    function modeColor(mode, fresh) {
        if (!fresh) return modeOffline
        if (mode === "OBSERVE_ONLY") return modeObserveOnly
        if (mode === "KINEMATIC") return modeKinematic
        if (mode === "SITL_CONTROL") return modeSitlControl
        return modeOffline
    }
}
