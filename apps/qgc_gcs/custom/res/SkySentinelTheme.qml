import QtQuick

QtObject {
    // Dark Industrial HUD Palette
    readonly property color bgBase: "#0E131A"
    readonly property color bgPanel: "#E6161E29"
    readonly property color bgCard: "#EB1E293B"
    readonly property color borderSubtle: "#334155"
    readonly property color textPrimary: "#F1F5F9"
    readonly property color textSecondary: "#94A3B8"
    readonly property color accentCyan: "#38BDF8"
    readonly property color accentBlue: "#0EA5E9"

    // Mode Badge Colors (High Contrast)
    readonly property color modeObserveOnly: "#2563EB"   // 只读蓝
    readonly property color modeKinematic: "#D97706"     // 运动学琥珀
    readonly property color modeSitlControl: "#DC2626"   // SITL 飞控红
    readonly property color modeOffline: "#475569"       // 离线灰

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

    function linkStateLabel(state) {
        if (state === "ONLINE") return "已连接"
        if (state === "CONNECTING") return "连接中"
        if (state === "STALE") return "信号延迟"
        if (state === "OFFLINE") return "已断开"
        if (state === "DISCONNECTED") return "未连接"
        return state || "未知"
    }

    function backendModeLabel(mode, fresh) {
        if (!fresh) return "离线 / 无遥测"
        if (mode === "OBSERVE_ONLY") return "只读观察模式"
        if (mode === "KINEMATIC") return "运动学仿真模式"
        if (mode === "SITL_CONTROL") return "SITL 飞控仿真"
        return mode || "未知模式"
    }

    function motionStateLabel(state) {
        var map = {
            "IDLE": "空闲待命",
            "READY_HOVER": "悬停就绪",
            "HOVER": "悬停保持",
            "HOLDING": "悬停保持",
            "TAKING_OFF": "起飞中",
            "TAKEOFF": "起飞中",
            "NAVIGATING": "航线执行中",
            "EXECUTING_PATH": "轨迹跟踪中",
            "PAUSED": "已暂停",
            "LANDING": "降落中",
            "LANDED": "已着陆",
            "ABORTING": "紧急中止中",
            "ABORTED": "已中止",
            "UNKNOWN": "未知"
        }
        return map[state] || (state || "未知")
    }

    function abortPhaseLabel(phase) {
        var map = {
            "NONE": "正常待命",
            "MISSION_ABORTED": "任务已中止",
            "HANDOVER_REQUESTED": "请求控权交接",
            "AWAITING_PX4_CONFIRMATION": "等待飞控确认",
            "SAFE_EXIT_COMPLETE": "安全退出完成"
        }
        return map[phase] || (phase || "未知")
    }

    function missionStateLabel(state) {
        var map = {
            "IDLE": "空闲",
            "RUNNING": "巡检执行中",
            "INSPECTING": "巡检执行中",
            "PAUSED": "已暂停",
            "COMPLETED": "已完成",
            "CANCELLED": "已取消",
            "ABORTED": "已中止",
            "FAILED": "执行失败"
        }
        return map[state] || (state || "空闲")
    }

    function lifecycleStateLabel(state) {
        var map = {
            "PENDING": "待巡检",
            "NAVIGATING": "飞往点位",
            "ARRIVED": "已到达",
            "ALIGNING": "姿态对准",
            "CAPTURING": "图像采集",
            "PERCEIVING": "视觉识别",
            "EVALUATING": "异常诊断",
            "COMPLETED": "已完成",
            "SKIPPED": "已跳过",
            "ABORTED": "已中止",
            "FAILED": "失败"
        }
        return map[state] || (state || "未知")
    }

    function deviceTypeLabel(dtype) {
        var map = {
            "gauge": "压力表",
            "pressure_gauge": "压力表",
            "valve": "管道阀门",
            "cabinet": "配电柜",
            "electrical_cabinet": "配电柜",
            "pipe": "管廊管道",
            "tank": "储罐",
            "pump": "工业泵"
        }
        return map[dtype] || (dtype || "未知设备")
    }

    function diagnosticStatusLabel(status) {
        var map = {
            "NORMAL": "状态正常",
            "ANOMALY_SUSPECTED": "疑似异常",
            "ANOMALY_DETECTED": "确认异常",
            "UNKNOWN": "待评估"
        }
        return map[status] || (status || "待评估")
    }

    function anomalyTypeLabel(atype) {
        var map = {
            "NONE": "无异常",
            "GAUGE_OVERPRESSURE": "仪表超压",
            "VALVE_LEAK": "阀门泄漏",
            "CABINET_OPEN": "柜门未关",
            "THERMAL_OVERHEAT": "设备过温",
            "CORROSION": "管壁锈蚀"
        }
        return map[atype] || (atype || "无异常")
    }

    function reviewStatusLabel(status) {
        var map = {
            "UNREVIEWED": "待复核",
            "CONFIRMED_ANOMALY": "已确认异常",
            "FALSE_POSITIVE": "误报忽略",
            "NEEDS_REINSPECTION": "需复检"
        }
        return map[status] || (status || "待复核")
    }

    function explorationStateLabel(state) {
        var map = {
            "IDLE": "待机",
            "STARTING": "启动中",
            "RUNNING": "自主探索中",
            "EXPLORING": "自主探索中",
            "COMPLETED": "探索完成",
            "CANCELLED": "已取消",
            "RELEASED": "已释放控制权",
            "FAILED": "探索失败"
        }
        return map[state] || (state || "待机")
    }

    function handoverStateLabel(state) {
        var map = {
            "NONE": "未交接",
            "PENDING": "待交接",
            "READY": "可交接",
            "HANDED_OVER": "已交接",
            "BLOCKED": "已阻断"
        }
        return map[state] || (state || "未交接")
    }

    function videoSourceLabel(src) {
        if (src === "RAW") return "原始相机画面"
        if (src === "ANNOTATED") return "AI 识别标注画面"
        return "未连接"
    }

    function errorCodeLabel(code) {
        var map = {
            "OK": "成功",
            "SERVICE_UNAVAILABLE": "服务不可用",
            "STALE_SOURCE": "遥测超时",
            "REJECTED_READ_ONLY": "安全门禁拦截",
            "MAP_VERSION_MISMATCH": "地图版本不匹配",
            "INVALID_COMMAND": "指令无效",
            "TIMEOUT": "请求超时"
        }
        return map[code] || (code || "未知")
    }
}
