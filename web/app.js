"use strict";

const $ = (id) => document.getElementById(id);
const SAVED_API_KEY_MASK = "••••••••••••";

const sourceLabels = {
  low_state: "低层状态",
  bms: "电池 BMS",
  secondary_bms: "电池① BMS",
  secondary_imu: "躯干 IMU",
  mainboard: "主板状态",
  odometry: "里程计",
};

const statusLabels = {
  online: "在线",
  delayed: "延迟",
  offline: "离线",
};

const capabilityLabels = {
  telemetry: ["遥测", "Telemetry"],
  locomotion: ["运动控制", "Locomotion"],
  joint_debug: ["关节调试", "Joint Debug"],
  joint_teach: ["关节示教", "Joint Teach"],
  audio: ["音频与语音", "Audio & Voice"],
  camera_rgb: ["RGB 摄像头", "RGB Camera"],
  camera_depth: ["深度摄像头", "Depth Camera"],
  lidar: ["激光雷达", "LiDAR"],
  slam: ["SLAM 建图导航", "SLAM Mapping & Navigation"],
  head_control: ["头部控制", "Head Control"],
};

const verificationLabels = {
  unsupported: ["未支持", "Unsupported"],
  implemented: ["已实现", "Implemented"],
  mock_verified: ["Mock 已验证", "Mock verified"],
  readonly_verified: ["只读已验证", "Read-only verified"],
  control_verified: ["控制已验证", "Control verified"],
  disabled: ["已禁用", "Disabled"],
};

const motorStateFaults = [
  [0x00000001, "过流"],
  [0x00000002, "瞬态过压"],
  [0x00000004, "持续过压"],
  [0x00000008, "瞬态欠压"],
  [0x00000010, "芯片过热"],
  [0x00000020, "MOS 过热/过冷"],
  [0x00000040, "MOS 温度异常"],
  [0x00000080, "壳体过热/过冷"],
  [0x00000100, "壳体温度异常"],
  [0x00000200, "绕组过热"],
  [0x00000400, "转子编码器 1 错误"],
  [0x00000800, "转子编码器 2 错误"],
  [0x00001000, "输出编码器错误"],
  [0x00002000, "标定/BOOT 数据错误"],
  [0x00004000, "异常复位"],
  [0x00008000, "电机锁定，主控认证错误"],
  [0x00010000, "芯片验证错误"],
  [0x00020000, "标定模式警告"],
  [0x00040000, "通信校验错误"],
  [0x00080000, "驱动版本过低"],
  [0x40000000, "电机端判断，PC 连接超时"],
  [0x80000000, "PC 端判读，电机断联超时"],
];

const go2MotorFaults = [
  [0x01, "过流"],
  [0x02, "过压"],
  [0x04, "驱动过热"],
  [0x08, "母线欠压"],
  [0x10, "绕组过热"],
  [0x20, "编码器异常"],
  [0x100, "电机通信中断"],
];

const go2FaultSources = {
  100: ["底层通讯固件", [[0x01, "运动控制 DDS 消息超时（官方已废弃）"], [0x02, "配电开关异常"], [0x10, "电池通信异常"], [0x20, "遥控器通信异常（官方已废弃）"], [0x40, "MCU 通信异常"], [0x80, "电机通信异常"]]],
  200: ["风扇（官方已废弃）", [[0x01, "左后方风扇堵转"], [0x02, "右后方风扇堵转"], [0x04, "前置风扇堵转"]]],
  400: ["雷达", [[0x01, "电机转速异常"], [0x02, "点云数据异常"], [0x04, "串口数据异常"]]],
  500: ["UWB", [[0x01, "UWB 串口打开异常"], [0x02, "机器人状态信息获取异常"]]],
};

const go2ComponentStateBits = [
  [0x01, "运动控制 DDS 消息超时（官方已废弃）"],
  [0x02, "板载电流异常"],
  [0x04, "未处于自动充电"],
  [0x10, "电池通信超时"],
  [0x20, "遥控器通信超时（官方已废弃）"],
  [0x40, "MCU 通信超时"],
  [0x80, "电机通信超时"],
];

const appState = {
  socket: null,
  reconnectDelay: 1000,
  reconnectTimer: null,
  lastMessageAt: 0,
  lastData: null,
  jointRows: new Map(),
  asrHistory: [],
  lastAsrKey: "",
  voiceReady: false,
  ttsBusy: false,
  ttsBackendInitialized: false,
  asrRequestInFlight: false,
  volumeRequestInFlight: false,
  volumeDraft: false,
  volumePointerId: null,
  volumeHoldUntil: 0,
  llmModeRequestInFlight: false,
  llmChatRequestInFlight: false,
  llmModeDraft: null,
  llmConfigDirty: false,
  customerVoiceConfigLoaded: false,
  customerVoiceConfigDirty: false,
  customerVoiceConfigRequestInFlight: false,
  customerConfigPersistenceAvailable: false,
  customerQaReplaceAvailable: false,
  lastCustomerConfigSyncAt: 0,
  llmActiveMode: null,
  llmModeAwaitingTelemetry: null,
  llmInputMode: "text",
  voiceTab: "llm",
  controlTab: "mode",
  lastLlmResponse: "",
  teachActionsKey: "",
  controlUnlocked: false,
  controlData: null,
  pendingControl: null,
  motionEnabled: false,
  motionInputOwned: false,
  keyboardMotionKeys: new Set(),
  pointerMotionKeys: new Map(),
  motionRequestInFlight: false,
  pendingMotionRequest: null,
  motionKeepaliveTimer: null,
  motionFsmFamily: null,
  robotManifest: null,
  robotManifestError: "",
  robotProducts: [],
  activeRobotProductId: "",
  robotSwitchInFlight: false,
  robotSwitchTarget: "",
  pcSession: null,
  pcBusy: false,
  pcPendingAction: "",
  pcInterfaces: [],
  pcInterfacesLoading: false,
  pcInterfacesError: false,
  motionPreset: {
    label: "低速",
    speedMode: 0,
    forwardSpeed: 0.5,
    lateralSpeed: 0.2,
    yawSpeed: 0.5,
  },
};

function number(value, digits = 3) {
  if (value === null || value === undefined || !Number.isFinite(Number(value))) {
    return "--";
  }
  return Number(value).toFixed(digits);
}

function integer(value) {
  if (value === null || value === undefined || !Number.isFinite(Number(value))) {
    return "--";
  }
  return String(Math.trunc(Number(value)));
}

function arrayText(values, digits = 3) {
  if (!Array.isArray(values)) return "--";
  return values.map((value) => number(value, digits)).join(" / ");
}

function setText(id, value) {
  const element = $(id);
  const text = String(value);
  if (element && element.textContent !== text) element.textContent = text;
}

function manifestText(zh, en) {
  return window.UiI18n?.language === "en" ? en : zh;
}

function manifestCapabilityState(descriptor) {
  if (!descriptor) return "unavailable";
  if (descriptor.implemented === false || descriptor.verification_level === "unsupported") {
    return "unsupported";
  }
  if (descriptor.implemented !== true) return "unavailable";
  return descriptor.available === true ? "available" : "unavailable";
}

function manifestCapabilityLabel(key) {
  const labels = capabilityLabels[key];
  return labels ? manifestText(labels[0], labels[1]) : String(key || "--");
}

function manifestVerificationLabel(level) {
  const labels = verificationLabels[level];
  return labels ? manifestText(labels[0], labels[1]) : String(level || "--");
}

function manifestCapabilityReason(descriptor, state, manifestError = "", compact = false) {
  if (manifestError) {
    return manifestText(
      "Robot Manifest 不可用，已安全禁用此能力入口。",
      "Robot Manifest is unavailable; this capability entry is safely disabled.",
    );
  }
  if (!descriptor) {
    return manifestText(
      "Robot Manifest 未声明此能力，已保持禁用。",
      "Robot Manifest does not declare this capability; it remains disabled.",
    );
  }
  const reason = typeof descriptor.reason === "string" ? descriptor.reason.trim() : "";
  if (descriptor.parameters?.reason_zh && descriptor.parameters?.reason_en) {
    return manifestText(descriptor.parameters.reason_zh, descriptor.parameters.reason_en);
  }
  if (descriptor.key === "audio" && reason === "go2_audio_hardware_unverified") {
    return manifestText(
      "机器人麦克风和扬声器尚未通过真机验证，语音功能暂不可用。",
      "The robot microphone and speaker have not passed hardware testing; voice is unavailable.",
    );
  }
  if (descriptor.key === "slam" && reason === "required_attachment_disabled") {
    if (compact) {
      return manifestText("需安装 Mid-360 雷达后才可使用", "Install a Mid-360 LiDAR to use");
    }
    return manifestText(
      "当前机器人未安装 Mid-360 雷达，建图与导航功能无法使用。请安装 Mid-360 雷达后再使用。",
      "A Mid-360 LiDAR is not installed on this robot, so mapping and navigation cannot be used. Install a Mid-360 LiDAR to use this feature.",
    );
  }
  if (compact && reason === "camera_external_preparation_required") {
    return manifestText("外部视频服务待准备", "External video service not ready");
  }
  if (reason) {
    return manifestText(`后端原因：${reason}`, `Backend reason: ${reason}`);
  }
  if (state === "unsupported") {
    return manifestText("当前机器人不支持此能力。", "This robot does not support this capability.");
  }
  if (state === "unavailable") {
    return manifestText("此能力当前不可用。", "This capability is currently unavailable.");
  }
  return "";
}

function setRobotManifestState(label, state) {
  const badge = $("robotManifestState");
  if (!badge) return;
  badge.textContent = label;
  badge.classList.remove("pending", "ready", "error");
  badge.classList.add(state);
}

function renderRobotCapabilityStrip(manifest, manifestError = "") {
  const strip = $("robotCapabilityStrip");
  if (!strip) return;
  strip.replaceChildren();

  if (!manifest) {
    const item = document.createElement("div");
    item.className = "source-item capability-item";
    item.dataset.i18nSkip = "";
    const detail = document.createElement("span");
    detail.textContent = manifestError
      ? manifestText("Robot Manifest · 获取失败，能力状态未知", "Robot Manifest · load failed; capability state unknown")
      : manifestText("Robot Manifest · 正在读取能力状态", "Robot Manifest · loading capability state");
    const chip = document.createElement("span");
    chip.className = `state-chip ${manifestError ? "offline" : "delayed"}`;
    chip.textContent = manifestError
      ? manifestText("不可用", "Unavailable")
      : manifestText("读取中", "Loading");
    item.append(detail, chip);
    strip.append(item);
    return;
  }

  for (const descriptor of manifest.capabilities) {
    if (descriptor.key === "lidar") continue;
    const state = manifestCapabilityState(descriptor);
    const startableWhenUnavailable =
      state === "unavailable" &&
      descriptor.parameters?.receiver_start_allowed_when_unavailable === "true";
    const item = document.createElement("div");
    item.className = "source-item capability-item";
    item.dataset.i18nSkip = "";
    const detail = document.createElement("span");
    const verification = manifestVerificationLabel(descriptor.verification_level);
    const reason = state === "available" || startableWhenUnavailable
      ? ""
      : manifestCapabilityReason(descriptor, state, "", true);
    const context = [
      verification,
      startableWhenUnavailable ? manifestText("可直接启动", "Ready to start") : reason,
    ].filter(Boolean).join(" · ");
    detail.textContent = `${manifestCapabilityLabel(descriptor.key)} · ${context || "--"}`;
    const chip = document.createElement("span");
    chip.className = `state-chip ${state === "available" || startableWhenUnavailable ? "online" : state === "unsupported" ? "offline" : "delayed"}`;
    chip.textContent = startableWhenUnavailable
      ? manifestText("可使用", "Usable")
      : state === "available"
        ? manifestText("可用", "Available")
        : state === "unsupported"
          ? manifestText("不支持", "Unsupported")
          : descriptor.implemented === true
            ? manifestText("待就绪", "Needs setup")
            : manifestText("暂不可用", "Unavailable");
    item.append(detail, chip);
    strip.append(item);
  }
}

function setCapabilityNotice(element, text) {
  let notice = element.querySelector(":scope > .capability-notice");
  if (!text) {
    notice?.remove();
    return;
  }
  if (!notice) {
    notice = document.createElement("p");
    notice.className = "capability-notice";
    notice.dataset.i18nSkip = "";
    element.prepend(notice);
  }
  notice.textContent = text;
}

function capabilityParameters(key) {
  return appState.robotManifest?.capabilities?.find((item) => item?.key === key)?.parameters || {};
}

function capabilityAvailable(key) {
  const descriptor = appState.robotManifest?.capabilities?.find((item) => item?.key === key);
  return manifestCapabilityState(descriptor) === "available";
}

function csvSet(value) {
  return new Set(typeof value === "string" ? value.split(",").map((item) => item.trim()).filter(Boolean) : []);
}

function profileCommandLabels(value) {
  const labels = new Map();
  for (const entry of String(value || "").split(";")) {
    const split = entry.indexOf(":");
    if (split < 1) continue;
    const [zh, en = zh, detail = ""] = entry.slice(split + 1).split("|");
    labels.set(entry.slice(0, split), {
      label: manifestText(zh, en),
      detail,
    });
  }
  return labels;
}

function profileModeTargets(value) {
  const targets = new Map();
  for (const entry of csvSet(value)) {
    const split = entry.lastIndexOf(":");
    if (split <= 0) continue;
    const target = Number(entry.slice(split + 1));
    if (Number.isInteger(target)) targets.set(entry.slice(0, split), target);
  }
  return targets;
}

function createProfileControlButton(command, label, targetFsm, dangerous = false) {
  const button = document.createElement("button");
  button.type = "button";
  button.className = `control-command${dangerous ? " warning" : ""}`;
  button.dataset.category = "mode";
  button.dataset.command = command;
  button.dataset.label = label?.label || command;
  button.dataset.profileGenerated = "true";
  if (dangerous) button.dataset.highDynamic = "true";
  if (Number.isInteger(targetFsm)) button.dataset.fsmId = String(targetFsm);
  button.disabled = true;

  const title = document.createElement("strong");
  title.textContent = label?.label || command;
  const detail = document.createElement("span");
  detail.textContent = label?.detail || command;
  button.append(title, detail);
  button.addEventListener("click", () => openControlConfirmation(button));
  return button;
}

function modeTransitionAllowed(command, control) {
  const parameters = capabilityParameters("locomotion");
  if (!parameters.mode_sources) return Number(control.fsm_mode) === 0;
  const fsmMode = Number(control.fsm_mode);
  if (fsmMode !== 0 && fsmMode !== Number(parameters.fsm_mode_unknown)) return false;
  const entry = parameters.mode_sources
    .split(";")
    .map((item) => item.trim())
    .find((item) => item.startsWith(`${command}:`));
  if (!entry) return false;
  return entry
    .slice(entry.indexOf(":") + 1)
    .split("|")
    .some((source) => Number(source) === Number(control.fsm_id));
}

function declaredTelemetrySources() {
  return csvSet(capabilityParameters("telemetry").declared_sources);
}

function telemetrySourceDeclared(key) {
  const declared = declaredTelemetrySources();
  return declared.size === 0 || declared.has(key);
}

function telemetrySourceFresh(sources, key) {
  return telemetrySourceDeclared(key) && sources?.[key]?.status === "online";
}

function applyTelemetrySourceVisibility() {
  document.querySelectorAll("[data-telemetry-source]").forEach((element) => {
    element.hidden = !telemetrySourceDeclared(element.dataset.telemetrySource);
  });
}

// Group only profiles that expose the quadruped walking workflow.
function renderWalkingModeGroups(commands, labels, targets, dangerousCommands) {
  const host = $("walkingModeGroups");
  const expanded = host.querySelector("details")?.open || false;
  host.replaceChildren();
  const a2Layout = commands.has("walk") && commands.has("run") && commands.has("climb");
  host.hidden = !commands.has("free_walk") && !a2Layout;
  if (host.hidden) return false;
  const remaining = new Set(commands);
  function group(parent, zh, en, order) {
    const available = order.filter((command) => remaining.has(command));
    if (!available.length) return;
    const section = document.createElement("section");
    const heading = document.createElement("h4");
    heading.textContent = manifestText(zh, en);
    const grid = document.createElement("div");
    grid.className = "control-button-grid compact";
    for (const command of available) {
      const button = createProfileControlButton(command, labels.get(command),
        targets.get(command), dangerousCommands.has(command));
      if (command === "stop_move") button.classList.add("stop-command");
      if (command === "damp") button.classList.add("critical");
      grid.append(button);
      remaining.delete(command);
    }
    if (zh) section.append(heading);
    section.append(grid);
    parent.append(section);
  }
  const title = document.createElement("h3");
  title.textContent = manifestText("常用模式", "Common modes");
  host.append(title);
  group(host, "", "", a2Layout
    ? ["stand_up", "balance_stand", "stop_move", "stand_down"]
    : ["stand_up", "free_walk", "stop_move", "stand_down"]);
  const advanced = document.createElement("details");
  advanced.open = expanded;
  const summary = document.createElement("summary");
  summary.textContent = manifestText("不常用模式 · 展开查看", "Less-used modes · expand to view");
  advanced.append(summary);
  if (a2Layout) {
    group(advanced, "步态切换", "Gait selection", ["walk", "run", "climb"]);
    group(advanced, "特殊姿态 · 进入与退出", "Special poses · enter and exit", [
      "left_side_gait_on", "left_side_gait_off", "right_side_gait_on", "right_side_gait_off",
      "hand_stand_on", "hand_stand_off", "biped_stand_on", "biped_stand_off",
    ]);
    group(advanced, "恢复站立", "Recovery stand", ["recovery_stand"]);
  } else {
    group(advanced, "坐姿与恢复", "Sitting and recovery", ["sit", "rise_sit", "recovery_stand"]);
    group(advanced, "特殊步态 · 进入与退出", "Special gaits · enter and exit", [
      "classic_walk_on", "classic_walk_off", "free_avoid_on", "free_avoid_off",
      "free_bound_on", "free_bound_off", "free_jump_on", "free_jump_off",
      "hand_stand_on", "hand_stand_off", "walk_upright_on", "walk_upright_off",
      "cross_step_on", "cross_step_off", "pose_on", "pose_off",
    ]);
  }
  group(advanced, "阻尼 · 可能失去姿态支撑", "Damping · posture support may be lost", ["damp"]);
  group(advanced, "其他模式", "Other modes", [...remaining]);
  host.append(advanced);
  return true;
}

function applyLocomotionPolicy(descriptor) {
  const parameters = descriptor?.parameters || {};
  const visibleCommands = csvSet(parameters.web_mode_commands);
  const labels = profileCommandLabels(parameters.web_mode_labels);
  const targets = profileModeTargets(parameters.mode_targets);
  const dangerousCommands = csvSet(parameters.dangerous_commands);
  const profileGrid = $("profileModeActionGrid");
  profileGrid?.replaceChildren();
  const grouped = renderWalkingModeGroups(visibleCommands, labels, targets, dangerousCommands);
  $("controlPanelMode").classList.toggle("walking-mode-layout", grouped);
  const modeTabDetail = $("controlTabMode").querySelector("small");
  modeTabDetail.dataset.i18nSkip = "";
  modeTabDetail.textContent = grouped || visibleCommands.has("walk")
    ? manifestText("站立 · 步态 · 停止与趴下", "Stand · gait · stop and lie down")
    : manifestText("零力矩 · 阻尼 · 运控模式", "Zero torque · damping · locomotion");
  const represented = new Set();
  document.querySelectorAll('.control-command[data-category="mode"]:not([data-profile-generated="true"])').forEach((button) => {
    const command = button.dataset.command;
    const key = command === "set_fsm_id" ? `${command}:${button.dataset.argument}` : command;
    button.hidden = grouped || !visibleCommands.has(key);
    if (!button.hidden) represented.add(key);
    const label = labels.get(key);
    if (label) {
      button.dataset.label = label.label;
      const title = button.querySelector("strong");
      const detail = button.querySelector("span");
      if (title) title.textContent = label.label;
      if (detail) detail.textContent = label.detail;
    }
    const target = targets.get(command);
    if (Number.isInteger(target)) {
      button.dataset.fsmId = String(target);
      const detail = button.querySelector("span");
      if (detail) detail.textContent = label?.detail || `FSM ${target}`;
    }
  });
  let generatedCount = 0;
  if (profileGrid && !grouped) {
    for (const command of visibleCommands) {
      if (represented.has(command)) continue;
      profileGrid.append(createProfileControlButton(
        command,
        labels.get(command),
        targets.get(command),
        dangerousCommands.has(command),
      ));
      generatedCount += 1;
    }
  }
  const profileSection = $("profileModeActionSection");
  if (profileSection) profileSection.hidden = generatedCount === 0;
  const motionStateGrid = $("motionStateActionGrid");
  const hasMotionStateActions = motionStateGrid
    ? [...motionStateGrid.querySelectorAll(".control-command")].some((button) => !button.hidden)
    : false;
  if (motionStateGrid) motionStateGrid.hidden = !hasMotionStateActions;
  const motionStateHeading = $("motionStateActionHeading");
  if (motionStateHeading) motionStateHeading.hidden = !hasMotionStateActions;
  const speedModes = csvSet(parameters.speed_modes);
  document.querySelectorAll(".motion-speed-button").forEach((button) => {
    button.hidden = !speedModes.has(button.dataset.speedMode);
  });
  if (parameters.speed_presets) {
    renderMotionPresetOptions("profile");
    const preset = motionPresetValues(appState.motionPreset.speedMode, "profile");
    appState.motionPreset = {...appState.motionPreset, ...preset};
    setText(
      "motionSpeedValue",
      `${appState.motionPreset.label} · ${number(preset.forwardSpeed, 2)} m/s`,
    );
  }
  const allowedFsm = [...csvSet(parameters.allowed_fsm)].join(" / ");
  const note = $("motionSafetyNote");
  if (note) {
    note.textContent = parameters.speed_presets
      ? manifestText(
          `W/S 前后、A/D 转向、Q/E 横移。按住移动、松开即停；窗口失焦、切页或通信异常会自动停止。各档均需处于 FSM ${allowedFsm}。`,
          `W/S forward/back, A/D turn, Q/E strafe. Hold to move and release to stop; blur, page changes, or communication loss stop motion automatically. All presets require FSM ${allowedFsm}.`,
        )
      : speedModes.size === 1 && speedModes.has("0")
      ? manifestText(
          `W/S 前后、A/D 转向、Q/E 横移。按住移动、松开即停；窗口失焦、切页或通信异常会自动停止。当前产品仅开放低速连续运动${allowedFsm ? `，需处于 FSM ${allowedFsm}` : ""}。`,
          `W/S forward/back, A/D turn, Q/E strafe. Hold to move and release to stop; blur, page changes, or communication loss stop motion automatically. This product exposes low-speed continuous motion only${allowedFsm ? ` in FSM ${allowedFsm}` : ""}.`,
        )
      : manifestText(
          "W/S 前后、A/D 转向、Q/E 横移。按住移动、松开即停；窗口失焦、切页或通信异常会自动停止。中/高速仅适用于走跑 FSM 801 / 802。",
          "W/S forward/back, A/D turn, Q/E strafe. Hold to move and release to stop; blur, page changes, or communication loss stop motion automatically. Medium/high speed is limited to walk/run FSM 801 / 802.",
        );
  }
}

function applyArmActionPolicy(descriptor) {
  const parameters = descriptor?.parameters || {};
  const actionIds = csvSet(parameters.arm_action_ids);
  document
    .querySelectorAll(".control-command[data-category=\"arm_action\"][data-command=\"execute\"]")
    .forEach((button) => {
      const profileAllowed = actionIds.has(button.dataset.argument);
      button.dataset.profileAllowed = profileAllowed ? "true" : "false";
      button.hidden = !profileAllowed;
    });
  const firmwareTeach = parameters.firmware_teach_actions === "true";
  const firmwareSection = $("firmwareTeachSection");
  const localTeachNotice = $("localTeachNotice");
  if (firmwareSection) firmwareSection.hidden = !firmwareTeach;
  if (localTeachNotice) localTeachNotice.hidden = firmwareTeach;
  if (appState.controlData) renderArmPresetActions(appState.controlData);
}

function applyControlActionPolicy(byKey) {
  const jointDebug = byKey.get("joint_debug");
  const locomotion = byKey.get("locomotion");
  const armParameters = jointDebug?.parameters || {};
  const armAvailable =
    manifestCapabilityState(jointDebug) === "available" &&
    (csvSet(armParameters.arm_action_ids).size > 0 ||
      armParameters.firmware_teach_actions === "true");
  const interactionCommands = csvSet(
    locomotion?.parameters?.interaction_action_commands,
  );
  const interactionAvailable =
    manifestCapabilityState(locomotion) === "available" &&
    interactionCommands.size > 0;
  const available = armAvailable || interactionAvailable;

  const tab = $("controlTabArm");
  const panel = $("controlPanelArm");
  if (tab) {
    tab.hidden = !available;
    tab.disabled = !available;
    tab.inert = !available;
    tab.dataset.capabilityState = available ? "available" : "unsupported";
  }
  if (panel) {
    panel.dataset.capabilityState = available ? "available" : "unsupported";
    panel.inert = !available;
  }

  const humanoidSection = $("humanoidActionSection");
  if (humanoidSection) humanoidSection.hidden = !armAvailable;
  const interactionSection = $("interactionActionSection");
  if (interactionSection) interactionSection.hidden = !interactionAvailable;

  const interactionOnly = interactionAvailable && !armAvailable;
  const both = interactionAvailable && armAvailable;
  setText(
    "controlSafetyTitle",
    interactionOnly
      ? manifestText(
          "危险：模式切换或机器狗高动态动作可能导致失衡、翻转或碰撞。",
          "Danger: mode changes or high-dynamic quadruped actions can cause loss of balance, flips, or collisions.",
        )
      : manifestText(
          "危险：模式切换或机器人动作可能导致失衡、倒地或碰撞。",
          "Danger: mode switching or robot actions may cause loss of balance, falls, or collisions.",
        ),
  );
  setText(
    "controlSafetyDetail",
    interactionOnly
      ? manifestText(
          "执行前清空周围人员和障碍物；阻尼不提供平衡控制，空翻、跳跃、倒立等动作只应在空旷防滑区域执行。",
          "Clear people and obstacles before execution. Damping provides no balance control; flips, jumps, handstands, and similar actions should only run in a clear non-slip area.",
        )
      : manifestText(
          "执行前清空周围人员和障碍物并可靠支撑机器人；阻尼和零力矩不提供平衡控制。",
          "Clear people and obstacles and securely support the robot before execution; Damping and Zero Torque do not provide balance control.",
        ),
  );
  setText("controlActionTabCode", interactionOnly || both ? "ACT" : "ARM");
  setText(
    "controlActionTabTitle",
    interactionOnly
      ? manifestText("高层动作", "High-level Actions")
      : both
        ? manifestText("动作与互动", "Actions & Interaction")
        : manifestText("上肢动作与示教", "Upper-body Actions & Teaching"),
  );
  setText(
    "controlActionTabDetail",
    interactionOnly
      ? manifestText("高层动作 · 安全确认", "High-level actions · safety confirmation")
      : both
        ? manifestText("预设动作 · 互动动作", "Preset · interaction actions")
        : manifestText("预设动作 · 固件示教动作", "Preset · firmware-taught actions"),
  );
  setText("controlActionPanelCode", interactionOnly ? "INTERACTION" : "ARM");
  setText(
    "controlActionPanelTitle",
    interactionOnly
      ? manifestText("机器狗高层动作", "Quadruped High-level Actions")
      : both
        ? manifestText("预设与互动动作", "Preset & Interaction Actions")
        : manifestText("上肢预设动作", "Upper-body Preset Actions"),
  );
  setText(
    "controlActionPanelTag",
    interactionOnly
      ? manifestText("SportClient · 需安全空间", "SportClient · clear area")
      : manifestText("需安全空间", "Clear area required"),
  );

  const grid = $("interactionActionGrid");
  if (grid) {
    grid.replaceChildren();
    if (interactionAvailable) {
      const labels = profileCommandLabels(
        locomotion?.parameters?.interaction_action_labels,
      );
      const targets = profileModeTargets(locomotion?.parameters?.mode_targets);
      const dangerousCommands = csvSet(locomotion?.parameters?.dangerous_commands);
      for (const command of interactionCommands) {
        grid.append(createProfileControlButton(
          command,
          labels.get(command),
          targets.get(command),
          dangerousCommands.has(command),
        ));
      }
      setText(
        "interactionActionHint",
        manifestText(
          `已按当前产品高层接口开放 ${interactionCommands.size} 个动作；高动态动作会显示警示并再次确认。`,
          `${interactionCommands.size} actions are exposed by this product's high-level API; high-dynamic actions are warned and reconfirmed.`,
        ),
      );
    }
  }
  if (!available && appState.controlTab === "arm") setControlTab("mode");
}

function applyManifestCapabilities(manifest, manifestError = "") {
  const byKey = new Map(
    Array.isArray(manifest?.capabilities)
      ? manifest.capabilities
          .filter((descriptor) => typeof descriptor?.key === "string")
          .map((descriptor) => [descriptor.key, descriptor])
      : [],
  );
  applyLocomotionPolicy(byKey.get("locomotion"));
  applyArmActionPolicy(byKey.get("joint_debug"));
  applyControlActionPolicy(byKey);

  document.querySelectorAll("[data-capability]").forEach((element) => {
    const descriptor = byKey.get(element.dataset.capability);
    const state = manifestCapabilityState(descriptor);
    const receiverStartAllowed =
      descriptor?.parameters?.receiver_start_allowed_when_unavailable === "true";
    const placeholder = Boolean(manifest) && !manifestError &&
      descriptor?.parameters?.ui_placeholder === "true";
    const viewWhenUnavailable =
      element.hasAttribute("data-capability-view-when-unavailable") &&
      Boolean(manifest) && !manifestError &&
      descriptor?.reason !== "pc_camera_transport_unavailable" &&
      descriptor?.implemented === true && state === "unavailable";
    const capabilityBlocked =
      Boolean(manifestError) || !manifest ||
      state === "unsupported" ||
      (state !== "available" && !receiverStartAllowed);
    const blocked = capabilityBlocked && !viewWhenUnavailable;
    element.dataset.capabilityState = manifestError || !manifest ? "unavailable" : state;
    element.dataset.capabilityPlaceholder = placeholder ? "true" : "false";
    element.inert = blocked;
    if (blocked) element.setAttribute("aria-disabled", "true");
    else element.removeAttribute("aria-disabled");

    const isEntry = element.hasAttribute("data-capability-entry");
    const reason = capabilityBlocked ? manifestCapabilityReason(descriptor, state, manifestError) : "";
    if (isEntry && "disabled" in element) element.disabled = blocked;
    if (isEntry) {
      if (reason) element.title = reason;
      else element.removeAttribute("title");
    }
    if (manifest && !manifestError && state === "unsupported") element.hidden = !placeholder;

    setCapabilityNotice(
      element,
      !isEntry && capabilityBlocked && (state !== "unsupported" || placeholder) ? reason : "",
    );
  });
}

function renderRobotManifestPlaceholder(failed = false) {
  const displayName = manifestText("机器人", "Robot");
  const poseTitle = manifestText("三维关节姿态", "3D Joint Pose");
  setText(
    "robotWorkstationLabel",
    manifestText(`${displayName} · 机器人工作台`, `${displayName} · ROBOT WORKSTATION`),
  );
  setText("robotCoreLabel", "--");
  setText("robotPoseEyebrow", manifestText(`${displayName} · 姿态`, `${displayName} · POSE`));
  setText("robotPoseTitle", `${displayName} · ${poseTitle}`);
  setText("robotJointStatusTitle", manifestText("机器人关节状态", "Robot Joint Status"));
  setText(
    "robotJointCountLabel",
    manifestText("关节 · 左键旋转 · 右键平移 · 指针缩放", "Joints · left-drag rotate · right-drag pan · cursor zoom"),
  );
  setText(
    "robotOverviewSummary",
    failed
      ? manifestText(
          "Robot Manifest 获取失败；产品结构与能力保持未知，相关入口已安全禁用。",
          "Robot Manifest failed to load; product structure and capabilities remain unknown, and related entries are safely disabled.",
        )
      : manifestText(
          "正在读取 Robot Manifest；产品结构与能力在确认前保持未知。",
          "Loading Robot Manifest; product structure and capabilities remain unknown until confirmed.",
        ),
  );
  setText("fsm802DofLabel", "FSM 802");
  setText(
    "footerProductLabel",
    manifestText(`${displayName} WEB CONTROL · 安全互锁`, `${displayName} WEB CONTROL · SAFETY INTERLOCKED`),
  );
}

function renderRobotManifest(manifest) {
  const identity = manifest.identity || {};
  const model = manifest.model || {};
  const displayName = typeof identity.display_name === "string" && identity.display_name.trim()
    ? identity.display_name.trim()
    : manifestText("当前机器人", "Current Robot");
  const productId = typeof identity.product_id === "string" && identity.product_id.trim()
    ? identity.product_id.trim()
    : "--";
  const dof = Number(model.dof);
  const hasDof = Number.isInteger(dof) && dof >= 0;
  const poseTitle = manifestText("三维关节姿态", "3D Joint Pose");

  setText(
    "robotWorkstationLabel",
    manifestText(`${displayName} · 机器人工作台`, `${displayName} · ROBOT WORKSTATION`),
  );
  setText("robotCoreLabel", productId.toUpperCase());
  setText("robotPoseEyebrow", manifestText(`${displayName} · 姿态`, `${displayName} · POSE`));
  setText(
    "robotPoseTitle",
    model.supported === true && typeof model.model_name === "string" && model.model_name
      ? `${model.model_name} · ${poseTitle}`
      : `${displayName} · ${poseTitle}`,
  );
  setText(
    "robotJointStatusTitle",
    hasDof
      ? manifestText(`${displayName} · ${dof} 关节状态`, `${displayName} · ${dof} Joint Status`)
      : manifestText(`${displayName} · 关节状态`, `${displayName} · Joint Status`),
  );
  setText(
    "robotJointCountLabel",
    hasDof
      ? manifestText(`${dof}关节 · 左键旋转 · 右键平移 · 指针缩放`, `${dof} joints · left-drag rotate · right-drag pan · cursor zoom`)
      : manifestText("关节 · 左键旋转 · 右键平移 · 指针缩放", "Joints · left-drag rotate · right-drag pan · cursor zoom"),
  );
  setText(
    "robotOverviewSummary",
    hasDof
      ? manifestText(
          `${displayName} · ${dof} DoF；本地 URDF 仍按 mode_machine 选择，姿态同步 ${dof} 个 Manifest 关节。`,
          `${displayName} · ${dof} DoF; local URDF selection still follows mode_machine, with ${dof} Manifest joints synchronized for pose.`,
        )
      : manifestText(
          `${displayName}；本地 URDF 仍按 mode_machine 选择，结构与能力来自 Robot Manifest。`,
          `${displayName}; local URDF selection still follows mode_machine, while structure and capabilities come from Robot Manifest.`,
        ),
  );
  setText(
    "fsm802DofLabel",
    hasDof
      ? manifestText(`FSM 802 · 新版 ${dof}DoF`, `FSM 802 · New ${dof}DoF`)
      : "FSM 802",
  );
  setText(
    "footerProductLabel",
    manifestText(`${displayName} WEB CONTROL · 安全互锁`, `${displayName} WEB CONTROL · SAFETY INTERLOCKED`),
  );
  setRobotManifestState(manifestText("已加载", "Loaded"), "ready");
  renderRobotCapabilityStrip(manifest);
  applyManifestCapabilities(manifest);
  applyTelemetrySourceVisibility();
}

function renderRobotManifestFailure(error) {
  appState.robotManifest = null;
  appState.robotManifestError = String(error?.message || error || "manifest_unavailable");
  window.robotManifest = null;
  renderRobotManifestPlaceholder(true);
  setRobotManifestState(manifestText("获取失败", "Load failed"), "error");
  renderRobotCapabilityStrip(null, appState.robotManifestError);
  applyManifestCapabilities(null, appState.robotManifestError);
  window.dispatchEvent(new CustomEvent("unirobo:manifest", { detail: null }));
}

function sessionHeaders(headers = {}) {
  return appState.pcSession ? {...headers, "X-Unirobo-PC-Session": appState.pcSession.session_id} : headers;
}
window.uniroboSessionHeaders = sessionHeaders;

async function fetchWithTimeout(url, options = {}, timeoutMs = 1500) {
  const controller = new AbortController();
  const timeout = setTimeout(() => controller.abort(), timeoutMs);
  try {
    return await fetch(url, { ...options, signal: controller.signal });
  } finally {
    clearTimeout(timeout);
  }
}

async function loadRobotManifest() {
  renderRobotManifestPlaceholder(false);
  setRobotManifestState(manifestText("正在读取", "Loading"), "pending");
  renderRobotCapabilityStrip(null);
  applyManifestCapabilities(null);
  try {
    const response = await fetchWithTimeout("/api/robot/manifest", { cache: "no-store" });
    if (!response.ok) throw new Error(`manifest_http_${response.status}`);
    const manifest = await response.json();
    if (
      manifest?.schema_version !== 1 ||
      !manifest.identity ||
      !manifest.model ||
      !Array.isArray(manifest.joints) ||
      !Array.isArray(manifest.capabilities)
    ) {
      throw new Error("manifest_schema_invalid");
    }
    appState.robotManifest = manifest;
    appState.robotManifestError = "";
    applyActiveRobotProduct(manifest.identity.product_id);
    window.robotManifest = manifest;
    renderRobotManifest(manifest);
    renderRobotSwitcher();
    window.dispatchEvent(new CustomEvent("unirobo:manifest", { detail: manifest }));
  } catch (error) {
    console.warn("Robot Manifest 获取失败，能力入口保持禁用", error);
    renderRobotManifestFailure(error);
  }
}

function applyActiveRobotProduct(productId) {
  const next = String(productId || "");
  if (!next) return;
  appState.activeRobotProductId = next;
  if (appState.robotSwitchTarget === next) {
    appState.robotSwitchInFlight = false;
    appState.robotSwitchTarget = "";
  }
}

function closeRobotMenu() {
  const button = $("robotMenuButton");
  const menu = $("robotMenu");
  if (!button || !menu) return;
  menu.hidden = true;
  button.setAttribute("aria-expanded", "false");
}

function renderRobotSwitcher() {
  const label = $("robotSwitcherLabel");
  const button = $("robotMenuButton");
  const value = $("robotMenuValue");
  const menu = $("robotMenu");
  if (!label || !button || !value || !menu) return;

  label.textContent = appState.pcSession
    ? manifestText("所选型号", "Selected model") : manifestText("机器人", "Robot");
  const active = appState.robotProducts.find(
    (product) => product.product_id === appState.activeRobotProductId,
  );
  const target = appState.robotProducts.find(
    (product) => product.product_id === appState.robotSwitchTarget,
  );
  const displayName = active?.display_name ||
    appState.robotManifest?.identity?.display_name || "--";
  value.textContent = appState.robotSwitchInFlight
    ? manifestText(`切换至 ${target?.display_name || appState.robotSwitchTarget}…`,
                   `Switching to ${target?.display_name || appState.robotSwitchTarget}…`)
    : displayName;
  button.disabled = appState.robotSwitchInFlight || appState.robotProducts.length === 0 ||
    appState.pcBusy || appState.pcSession?.recovery_required;
  button.setAttribute(
    "aria-label",
    manifestText(`机器人产品：${displayName}`, `Robot product: ${displayName}`),
  );
  menu.setAttribute("aria-label", manifestText("机器人产品", "Robot product"));

  const options = appState.robotProducts.map((product) => {
    const option = document.createElement("button");
    option.className = "language-option";
    option.type = "button";
    option.setAttribute("role", "option");
    option.setAttribute(
      "aria-selected",
      product.product_id === appState.activeRobotProductId ? "true" : "false",
    );
    option.dataset.robotProduct = product.product_id;
    const name = document.createElement("span");
    name.textContent = product.display_name;
    const code = document.createElement("small");
    code.textContent = String(product.product_id).toUpperCase();
    option.append(name, code);
    return option;
  });
  menu.replaceChildren(...options);
}

async function loadRobotProducts() {
  try {
    const response = await fetchWithTimeout("/api/robot/products", { cache: "no-store" });
    if (!response.ok) throw new Error(`robot_products_http_${response.status}`);
    const payload = await response.json();
    if (!Array.isArray(payload?.products)) throw new Error("robot_products_schema_invalid");
    appState.robotProducts = payload.products.filter(
      (product) => typeof product?.product_id === "string" &&
        typeof product?.display_name === "string",
    );
    if (typeof payload.active_product_id === "string") {
      applyActiveRobotProduct(payload.active_product_id);
    }
  } catch (error) {
    console.warn("机器人产品列表获取失败", error);
    appState.robotProducts = [];
  }
  renderRobotSwitcher();
}

async function waitForRobotSwitch(productId) {
  for (let attempt = 0; attempt < 40; attempt += 1) {
    await new Promise((resolve) => setTimeout(resolve, 250));
    await loadRobotProducts();
    if (appState.activeRobotProductId !== productId) continue;
    await loadRobotManifest();
    return;
  }
  throw new Error("robot_switch_timeout");
}

function robotSwitchFailureMessage(error, targetProduct) {
  const currentProduct = appState.robotProducts.find(
    (item) => item.product_id === appState.activeRobotProductId,
  );
  const currentName = currentProduct?.display_name ||
    appState.robotManifest?.identity?.display_name ||
    appState.activeRobotProductId.toUpperCase() || manifestText("当前机器人", "the current robot");
  const targetName = targetProduct?.display_name || manifestText("目标机器人", "the target robot");
  if (String(error?.message || error) === "robot_switch_unavailable") {
    return manifestText(
      `机器人切换失败：当前机器人是 ${currentName}，不是 ${targetName}，因此不能切换到 ${targetName}。`,
      `Robot switch failed: this robot is ${currentName}, not ${targetName}, so it cannot switch to ${targetName}.`,
    );
  }
  if (String(error?.message || error) === "robot_switch_timeout") {
    return manifestText(
      `机器人切换超时：请刷新页面，确认当前机器人是否仍为 ${currentName}。`,
      `Robot switch timed out. Refresh the page and check whether the current robot is still ${currentName}.`,
    );
  }
  return manifestText(
    `机器人切换失败：暂时无法从 ${currentName} 切换到 ${targetName}，请稍后重试。`,
    `Robot switch failed: unable to switch from ${currentName} to ${targetName}. Please try again later.`,
  );
}

async function requestRobotSwitch(productId) {
  if (appState.robotSwitchInFlight || productId === appState.activeRobotProductId) {
    closeRobotMenu();
    return;
  }
  const product = appState.robotProducts.find((item) => item.product_id === productId);
  if (!product) return;
  if (appState.pcSession) {
    closeRobotMenu();
    await pcAction("/api/robot/switch", { product_id: productId });
    return;
  }
  const confirmed = window.confirm(manifestText(
    `确认切换到 ${product.display_name}？请先确认当前物理机器人型号一致；服务会安全停止并以该产品配置重新启动。`,
    `Switch to ${product.display_name}? First confirm the physical robot matches; the service will stop safely and restart with that product profile.`,
  ));
  if (!confirmed) {
    closeRobotMenu();
    return;
  }

  appState.robotSwitchInFlight = true;
  appState.robotSwitchTarget = productId;
  closeRobotMenu();
  renderRobotSwitcher();
  try {
    const response = await fetchWithTimeout("/api/robot/switch", {
      method: "POST",
      headers: sessionHeaders({ "Content-Type": "application/json" }),
      body: JSON.stringify({ product_id: productId }),
    });
    const result = await response.json();
    if (!response.ok || result?.accepted !== true) {
      throw new Error(result?.error || `robot_switch_http_${response.status}`);
    }
    if (result.restarting === true) {
      await waitForRobotSwitch(productId);
    } else {
      applyActiveRobotProduct(productId);
      renderRobotSwitcher();
    }
  } catch (error) {
    try {
      await waitForRobotSwitch(productId);
      return;
    } catch {}
    appState.robotSwitchInFlight = false;
    appState.robotSwitchTarget = "";
    renderRobotSwitcher();
    console.warn("机器人切换失败", error);
    window.alert(robotSwitchFailureMessage(error, product));
  }
}

function initRobotSwitcher() {
  const switcher = $("robotSwitcher");
  const button = $("robotMenuButton");
  const menu = $("robotMenu");
  if (!switcher || !button || !menu) return;
  button.addEventListener("click", () => {
    const opening = menu.hidden;
    menu.hidden = !opening;
    button.setAttribute("aria-expanded", opening ? "true" : "false");
  });
  menu.addEventListener("click", (event) => {
    const option = event.target.closest("[data-robot-product]");
    if (option) requestRobotSwitch(option.dataset.robotProduct);
  });
  document.addEventListener("click", (event) => {
    if (!switcher.contains(event.target)) closeRobotMenu();
  });
  document.addEventListener("keydown", (event) => {
    if (event.key !== "Escape" || menu.hidden) return;
    closeRobotMenu();
    button.focus();
  });
  renderRobotSwitcher();
}

function pcConnectionAction() {
  const session = appState.pcSession;
  const selected = $("pcInterface").value;
  return (session.interface && (!selected || selected === session.interface)) ||
    (!session.interface && session.state === "error") ? "disconnect" : "connect";
}

function shouldRefreshPcInterfaces() {
  return appState.pcSession && !appState.pcSession.interface && !appState.pcBusy &&
    !appState.pcInterfacesLoading && $("pcInterfaceMenu").hidden;
}

function renderPcSession() {
  const session = appState.pcSession;
  if (!session) return;
  const t = manifestText;
  const productName = String(session.selected_product_id || "robot").toUpperCase();
  const states = {
    disconnected: t("未连接", "Disconnected"),
    waiting_telemetry: t(`等待 ${productName} 遥测`, `Waiting for ${productName} telemetry`),
    online: t(`${productName} 遥测在线`, `${productName} telemetry online`),
    stale: t("遥测已过期", "Telemetry is stale"),
    network_unavailable: t("有线网络不可用", "Wired network unavailable"),
    error: t("连接异常，可只读恢复", "Connection error; read-only recovery available"),
  };
  const label = states[session.state] || states.error;
  setText("pcTitle", t("连接信息", "Connection info"));
  setText("pcInterfaceLabel", t("网卡", "Interface"));
  $("pcDetailsLabel").setAttribute("aria-label", t("连接信息", "Connection info"));
  $("pcDetailsLabel").title = t("连接信息", "Connection info");
  const selected = $("pcInterface").value;
  const disconnect = pcConnectionAction() === "disconnect";
  setText("pcConnect", appState.pcBusy
    ? appState.pcPendingAction === "/api/pc/disconnect" ? t("断开中…", "Disconnecting…")
      : appState.pcPendingAction === "/api/robot/switch" ? t("切换中…", "Switching…")
      : t("连接中…", "Connecting…")
    : disconnect ? t("断开", "Disconnect") : t("连接", "Connect"));
  const network = appState.pcInterfaces.find((item) => item.name === selected);
  const supported = appState.robotProducts.some((product) =>
    product.product_id === session.selected_product_id && product.pc_connect_supported);
  $("pcConnect").disabled = appState.pcBusy || session.recovery_required || (!disconnect &&
    (!supported || !network?.up || !network.ipv4.length || appState.pcInterfacesError));
  $("pcInterface").disabled = appState.pcBusy || session.recovery_required;
  $("pcInterfaceButton").disabled = appState.pcBusy || session.recovery_required;
  setText("pcInterfaceValue", selected || t("选择网卡", "Select interface"));
  $("pcInterfaceMenu").setAttribute("aria-label", t("有线网卡", "Wired interfaces"));
  $("pcInterfaceMenu").querySelectorAll("[data-pc-interface]").forEach((option) => {
    option.setAttribute("aria-selected", option.dataset.pcInterface === selected ? "true" : "false");
  });
  $("robotMenuButton").disabled = appState.pcBusy || session.recovery_required || !appState.robotProducts.length;
  const armStates = {
    idle: t("无本会话上肢动作", "No arm action in this session"),
    dispatching: t("上肢 RPC 处理中，物理进度未知", "Arm RPC in progress; physical progress unknown"),
    completed_mock: t("模拟动作已完成", "Mock action completed"),
    running_reported: t("固件报告有动作执行中（最近 RPC）", "Firmware reported an executing action (last RPC)"),
    holding_reported: t("固件报告动作保持（最近 RPC）", "Firmware reported an action hold (last RPC)"),
    unknown: t("上肢动作完成/释放状态未知", "Arm completion/release is unknown"),
    lost: t("上肢状态失联，不能确认完成或释放", "Arm state lost; completion/release unconfirmed"),
  };
  setText("pcArmState", session.interface ? armStates[session.arm_action_state] || armStates.unknown : "");
  const needsRecovery = session.interface && (session.recovery_required ||
    session.state !== "online" || !["idle", "completed_mock"].includes(session.arm_action_state));
  $("pcRecover").hidden = !needsRecovery;
  $("pcRecover").disabled = appState.pcBusy;
  setText("pcRecover", t("只读恢复连接", "Recover read-only connection"));
  $("pcConfirmRecovery").hidden = !session.recovery_required || !session.worker_readonly;
  $("pcConfirmRecovery").disabled = appState.pcBusy;
  setText("pcConfirmRecovery", t("确认现场停止并断开", "Confirm field stop and disconnect"));
  setText("pcRecoveryNotice", session.recovery_required
    ? t("恢复隔离中：只订阅遥测，旧任务状态未知。现场结束所有动作、示教保持和 SLAM 任务后，可确认停止并断开，无需等待遥测恢复，再手动连接。", "Recovery isolation: telemetry only; previous tasks are unknown. End all actions, teaching holds and SLAM tasks on site, then confirm stop and disconnect without waiting for telemetry to recover. Connect manually afterwards.")
    : needsRecovery ? t("缺少停止证据或动作状态未知时，可重建同一目标的只读连接。活跃的本机控制仍会阻止恢复；不会发送停止或释放命令。", "If stop evidence or action completion is missing, rebuild a read-only connection to the same target. Active local control still blocks recovery; no stop/release command is sent.") : "");
  const last = session.last_received_ms
    ? new Date(session.last_received_ms).toLocaleTimeString(undefined, { hour12: false }) : "--";
  setText("pcDetail", t(
    `当前网卡：${session.interface || "未连接"}\nIPv4：${session.network?.ipv4?.join(", ") || "--"}\n最近数据：${last}`,
    `Current interface: ${session.interface || "Not connected"}\nIPv4: ${session.network?.ipv4?.join(", ") || "--"}\nLast data: ${last}`,
  ));
  $("pcInterface").title = appState.pcInterfacesError
    ? t("暂时无法检测网卡，将自动重试", "Unable to detect interfaces; retrying automatically")
    : !appState.pcInterfaces.length
      ? t("未检测到有线网卡，请插入网卡或网线", "No wired interface detected. Plug in an Ethernet adapter or cable")
      : network ? `${network.name} · IPv4: ${network.ipv4.join(", ") || "--"}`
      : t("选择与机器人相连的有线网卡", "Select the wired interface connected to your robot");
  $("pcInterfaceButton").title = $("pcInterface").title;
  const notice = appState.pcInterfacesError ? t("暂时无法检测网卡，请检查网卡连接，系统将自动重试。", "Unable to detect interfaces. Check the adapter connection; detection will retry automatically.")
    : !appState.pcInterfaces.length ? t("未检测到有线网卡，请插入网卡或网线，列表会自动更新。", "No wired interface detected. Plug in an Ethernet adapter or cable; the list updates automatically.")
    : !supported ? t("此型号暂不支持电脑直连，请选择 G1 或 R1。", "PC connection is currently available for G1 and R1. Please select one of them.")
    : session.interface && selected && selected !== session.interface
      ? t(`点击“连接”将切换到 ${selected}，当前连接会断开。`, `Connect to switch to ${selected}. The current connection will end.`)
      : t("选择与机器人相连的有线网卡。同一网络请仅连接一台机器人；切换前须结束控制任务。", "Select the wired interface connected to your robot. Use one robot per network. End control tasks before switching.");
  setText("pcNotice", session.mock ? t(`模拟演示 · ${notice}`, `Mock demo · ${notice}`) : notice);
  const online = session.state === "online";
  const control = appState.controlData;
  const controlStateMissing = online && control?.enabled === true &&
    (control.sport_state_received !== true || !Number.isFinite(control.sport_state_age_ms) ||
      control.sport_state_age_ms < 0 || control.sport_state_age_ms > 1000);
  $("staleBanner").hidden = online || session.state === "disconnected";
  setConnection(online ? "online" : "offline", session.mock ? t(`模拟 · ${label}`, `Mock · ${label}`) : label,
    controlStateMissing
      ? t("电脑直连 · SDK2 · 运控状态未更新", "Direct PC connection · SDK2 · Motion state unavailable")
      : t("电脑直连 · SDK2", "Direct PC connection · SDK2"));
  if (session.state === "disconnected") {
    setText("ddsState", t("未连接", "Disconnected"));
    setText("ddsDetail", t("请选择产品和有线网卡后连接", "Select a product and wired interface to connect"));
  }
}

function renderPcInterfaces() {
  const select = $("pcInterface");
  const previous = select.value || appState.pcSession?.interface;
  const placeholder = document.createElement("option");
  placeholder.value = "";
  placeholder.textContent = manifestText("选择网卡", "Select interface");
  const options = appState.pcInterfaces.map((item) => {
    const option = document.createElement("option");
    option.value = item.name;
    option.textContent = item.name;
    option.title = `${item.name} · IPv4: ${item.ipv4.join(", ") || "--"} · ${item.up ? "UP" : "DOWN"}`;
    option.disabled = !item.up || !item.ipv4.length;
    return option;
  });
  select.replaceChildren(placeholder, ...options);
  select.value = options.some((item) => item.value === previous) ? previous : "";
  const menuOptions = [placeholder, ...options].map((item) => {
    const option = document.createElement("button");
    option.type = "button";
    option.className = "language-option";
    option.setAttribute("role", "option");
    option.dataset.pcInterface = item.value;
    option.disabled = !!item.disabled;
    const name = document.createElement("span");
    name.textContent = item.textContent;
    option.append(name);
    if (item.value) {
      const info = document.createElement("small");
      const network = appState.pcInterfaces.find((entry) => entry.name === item.value);
      info.textContent = network.up && network.ipv4.length ? network.ipv4.join(", ")
        : manifestText("未就绪 · 请检查网线与 IPv4", "Not ready · check cable and IPv4");
      option.append(info);
    }
    return option;
  });
  $("pcInterfaceMenu").replaceChildren(...menuOptions);
  renderPcSession();
}

async function loadPcInterfaces() {
  if (appState.pcInterfacesLoading || appState.pcBusy) return;
  appState.pcInterfacesLoading = true;
  const sessionId = appState.pcSession.session_id;
  try {
    const response = await fetchWithTimeout("/api/pc/interfaces", { cache: "no-store" });
    if (!response.ok) throw new Error("interfaces_unavailable");
    const payload = await response.json();
    if (appState.pcBusy || sessionId !== appState.pcSession.session_id || !$("pcInterfaceMenu").hidden) return;
    appState.pcInterfaces = payload.interfaces;
    appState.pcInterfacesError = false;
    renderPcInterfaces();
  } catch {
    if (appState.pcBusy || sessionId !== appState.pcSession.session_id) return;
    appState.pcInterfacesError = true;
    renderPcSession();
  } finally {
    appState.pcInterfacesLoading = false;
  }
}

async function pcAction(path, payload = {}) {
  if (appState.pcBusy) return;
  appState.pcBusy = true;
  appState.pcPendingAction = path;
  setText("pcError", "");
  renderPcSession();
  try {
    const response = await fetchWithTimeout(path, {
      method: "POST", headers: sessionHeaders({ "Content-Type": "application/json" }),
      body: JSON.stringify(payload),
    }, 120000);
    const result = await response.json();
    if (!response.ok || !result.accepted) throw new Error(result.error);
    // Reload every view and WebSocket together; no old session data survives.
    location.reload();
  } catch (error) {
    const errors = {
      wired_interface_not_ready: manifestText("网卡未就绪：请检查网线和 IPv4 配置", "Interface not ready: check cable and IPv4 configuration"),
      pc_product_not_supported: manifestText("该产品尚未开放电脑直连", "PC connection is not available for this product"),
      worker_stop_timeout: manifestText("旧工作进程尚未退出，禁止创建新连接。请稍后重试只读恢复；若持续失败，检查该本机进程。", "The old worker has not exited; new connections are blocked. Retry read-only recovery shortly; if this persists, inspect that local process."),
      worker_start_failed: manifestText("无法建立连接，请检查网卡配置后重试", "Unable to connect. Check the interface configuration and try again"),
      pc_control_active: manifestText("控制资源仍被占用。内置动作状态未知时可使用只读恢复；本机活跃控制须先结束。", "Control resources remain occupied. Use read-only recovery for unknown firmware actions; end active local control first."),
      pc_recovery_required: manifestText("当前处于恢复隔离；请确认现场旧任务已结束，再点击“确认现场停止并断开”。遥测缺失不阻止现场确认。", "Recovery isolation is active. Confirm old tasks have ended on site, then choose Confirm field stop and disconnect. Missing telemetry does not block field confirmation."),
      pc_session_changed: manifestText("会话已变化，请刷新后重试。", "The session changed. Refresh and retry."),
      confirmation_required: manifestText("必须明确确认现场旧任务已经结束。", "Explicit confirmation that previous tasks ended on site is required."),
      pc_request_in_progress: manifestText("操作请求仍在处理中，请稍后再断开。", "An operation is still in progress. Retry disconnecting shortly."),
      pc_motion_active: manifestText("运动指令尚未结束，请先停止页面运动控制并等待指令完成。", "A motion command is still active. End page motion control and wait for completion."),
      pc_joint_control_active: manifestText("关节调试或示教仍在接管，请先点击停止 / 释放控制。", "Joint debugging or teaching still owns control. Use Stop / Release Control first."),
      pc_navigation_active: manifestText("建图或导航任务尚未结束，请先结束当前任务。", "Mapping or navigation is still active. End the current task first."),
      pc_robot_moving: manifestText("当前行走状态仍报告平面移动或转向，请确认机器人停稳后重试。", "The current walking state still reports planar motion or turning. Retry after the robot settles."),
      pc_stop_state_unavailable: manifestText("缺少新鲜停止证据；可使用只读恢复连接，再确认现场状态。", "Fresh stop evidence is missing. Recover a read-only connection, then confirm the field state."),
    };
    setText("pcError", errors[error.message] || manifestText(
      "连接操作未完成，请检查网络后重试", "Connection action failed. Check the network and try again",
    ));
    $("pcConnectionDetails").open = true;
    appState.pcBusy = false;
    appState.pcPendingAction = "";
    renderPcSession();
  }
}

function initializePcInterfaceMenu() {
  const switcher = $("pcInterfaceSwitcher");
  const button = $("pcInterfaceButton");
  const menu = $("pcInterfaceMenu");
  const details = $("pcConnectionDetails");
  const close = () => {
    menu.hidden = true;
    button.setAttribute("aria-expanded", "false");
  };
  button.addEventListener("click", () => {
    const opening = menu.hidden;
    menu.hidden = !opening;
    button.setAttribute("aria-expanded", String(opening));
    if (opening) {
      details.open = false;
      closeRobotMenu();
    }
  });
  menu.addEventListener("click", (event) => {
    const option = event.target.closest("[data-pc-interface]");
    if (!option || option.disabled) return;
    $("pcInterface").value = option.dataset.pcInterface;
    close();
    renderPcSession();
    button.focus();
  });
  switcher.addEventListener("keydown", (event) => {
    if (event.key === "Escape") {
      close();
      button.focus();
    } else if (["ArrowDown", "ArrowUp", "Home", "End"].includes(event.key)) {
      event.preventDefault();
      if (menu.hidden) button.click();
      const options = [...menu.querySelectorAll("[data-pc-interface]:not(:disabled)")];
      const index = options.indexOf(document.activeElement);
      const next = event.key === "Home" ? 0 : event.key === "End" ? options.length - 1
        : index < 0 ? (event.key === "ArrowDown" ? 0 : options.length - 1)
        : (index + (event.key === "ArrowDown" ? 1 : -1) + options.length) % options.length;
      options[next]?.focus();
    }
  });
  document.addEventListener("click", (event) => {
    if (!switcher.contains(event.target)) close();
    if (!details.contains(event.target)) details.open = false;
  });
  switcher.addEventListener("focusout", (event) => {
    if (!switcher.contains(event.relatedTarget)) close();
  });
}

async function initializePcSession() {
  try {
    const response = await fetchWithTimeout("/api/pc/session", { cache: "no-store" });
    if (!response.ok) return;
    const session = await response.json();
    if (!["pc_sdk2", "pc_readonly"].includes(session.runtime_mode)) return;
    appState.pcSession = session;
    window.uniroboPcMode = true;
    document.body.classList.add("pc-workspace");
    $("pcConnection").hidden = false;
    $("connectionPill").setAttribute("role", "status");
    $("connectionPill").setAttribute("aria-live", "polite");
    $("pcConnectionDetails").addEventListener("keydown", (event) => {
      if (event.key !== "Escape") return;
      $("pcConnectionDetails").open = false;
      $("pcDetailsLabel").focus();
    });
    initializePcInterfaceMenu();
    $("pcInterface").addEventListener("change", renderPcSession);
    $("pcConnect").addEventListener("click", () => {
      if (pcConnectionAction() === "disconnect") return pcAction("/api/pc/disconnect");
      return pcAction("/api/pc/connect", {
        product_id: appState.activeRobotProductId, interface: $("pcInterface").value,
      });
    });
    $("pcRecover").addEventListener("click", () => pcAction("/api/pc/recover", {
      session_id: appState.pcSession.session_id,
    }));
    $("pcConfirmRecovery").addEventListener("click", () => {
      const productName = String(appState.pcSession.selected_product_id || "robot").toUpperCase();
      if (!window.confirm(manifestText(
        `请由现场人员确认：机器人已可靠停止，所有旧运动、上肢/固件动作、关节接管、示教保持、建图和导航任务均已结束，当前网络仍是同一台 ${productName}。此操作只结束隔离会话，不会停止或释放机器人。确认后需手动重新连接。`,
        `On-site confirmation required: the robot is safely stopped; all previous motion, firmware/arm actions, joint control, teaching holds, mapping and navigation have ended; the same ${productName} remains on this network. This only ends the isolated session and sends no stop/release command. Reconnect manually afterwards.`,
      ))) return;
      return pcAction("/api/pc/confirm-recovery", {
        session_id: appState.pcSession.session_id, confirmed: true,
      });
    });
    await loadPcInterfaces();
    setInterval(() => {
      if (shouldRefreshPcInterfaces()) loadPcInterfaces();
    }, 5000);
    setInterval(async () => {
      if (appState.pcBusy) return;
      try {
        const response = await fetchWithTimeout("/api/pc/session", { cache: "no-store" });
        if (!response.ok) throw new Error("session_unavailable");
        const next = await response.json();
        if (next.session_id !== appState.pcSession.session_id) {
          appState.socket?.close();
          location.reload();
          return;
        }
        appState.pcSession = next;
      } catch {
        appState.pcSession.state = "error";
      }
      renderPcSession();
    }, 1000);
  } catch { /* Robot deployments do not have the PC session API. */ }
}

function setConnection(kind, label, detail) {
  const pill = $("connectionPill");
  pill.classList.remove("online", "offline");
  if (kind) pill.classList.add(kind);
  setText("connectionLabel", label);
  setText("connectionDetail", detail);
  setText("footerStatus", `${label} · ${detail}`);
  if (kind === "online" || kind === "offline") {
    window.g1ConnectionOnline = kind === "online";
    window.dispatchEvent(
      new CustomEvent("g1:connection", {
        detail: { online: kind === "online", label, detail },
      }),
    );
  }
}

function connect() {
  clearTimeout(appState.reconnectTimer);
  const protocol = location.protocol === "https:" ? "wss:" : "ws:";
  const url = `${protocol}//${location.host}/ws/telemetry`;
  setConnection("", "正在连接", "建立 WebSocket");

  let socket;
  try {
    socket = new WebSocket(url);
  } catch (error) {
    scheduleReconnect();
    return;
  }
  appState.socket = socket;

  socket.addEventListener("open", () => {
    appState.reconnectDelay = 1000;
    if (!appState.pcSession) setConnection("online", "遥测已连接", "只读 WebSocket");
    updateControlButtons();
    if (appState.robotSwitchInFlight) {
      loadRobotManifest();
      loadRobotProducts();
    }
  });

  socket.addEventListener("message", (event) => {
    try {
      const data = JSON.parse(event.data);
      if (appState.pcSession && data.pc_session_id !== appState.pcSession.session_id) return;
      appState.lastMessageAt = Date.now();
      appState.lastData = data;
      if (!appState.pcSession) $("staleBanner").hidden = true;
      render(data);
      if (appState.pcSession) {
        const source = data.sources?.low_state;
        if (appState.pcSession.interface &&
            !["error", "network_unavailable"].includes(appState.pcSession.state)) {
          const online = data.dds_initialized === true && source?.received === true && source.status === "online";
          appState.pcSession.state = online ? "online"
            : source?.received ? "stale" : "waiting_telemetry";
          appState.pcSession.dds_initialized = data.dds_initialized === true;
        }
        if (!source?.received) {
          for (const id of ["modeMachine", "modePr", "robotVersion", "robotTick"]) setText(id, "--");
        }
        renderPcSession();
      }
    } catch (error) {
      console.error("无法解析遥测数据", error);
    }
  });

  socket.addEventListener("close", () => {
    if (appState.socket === socket) appState.socket = null;
    if (appState.motionEnabled) {
      disableMotionControl("遥测连接断开，已自动停止运动");
    }
    if (appState.pcSession) {
      appState.pcSession.state = "error";
      renderPcSession();
    } else setConnection("offline", "连接已断开", "正在自动重连");
    $("staleBanner").hidden = false;
    updateControlButtons();
    scheduleReconnect();
  });

  socket.addEventListener("error", () => socket.close());
}

function scheduleReconnect() {
  clearTimeout(appState.reconnectTimer);
  appState.reconnectTimer = setTimeout(connect, appState.reconnectDelay);
  appState.reconnectDelay = Math.min(appState.reconnectDelay * 2, 10000);
}

function render(data) {
  window.g1LatestTelemetry = data;
  const robot = data.robot || {};
  const sources = data.sources || {};

  setText("sequence", integer(data.sequence));
  setText("modeMachine", integer(robot.mode_machine_raw));
  setText("modePr", `mode_pr ${integer(robot.mode_pr_raw)}`);
  setText(
    "robotVersion",
    Array.isArray(robot.version) ? robot.version.join(".") : "--",
  );
  setText("robotTick", `tick ${integer(robot.tick)}`);

  const timestamp = Number(appState.pcSession
    ? (data.sources?.low_state?.age_ms == null ? NaN : data.server_time_ms - data.sources.low_state.age_ms)
    : data.server_time_ms);
  setText(
    "lastUpdate",
    Number.isFinite(timestamp)
      ? new Date(timestamp).toLocaleTimeString("zh-CN", { hour12: false })
      : "--:--:--",
  );

  const declaredSourceKeys = Object.keys(sourceLabels).filter(telemetrySourceDeclared);
  const onlineCount = declaredSourceKeys.filter(
    (key) => sources[key]?.status === "online",
  ).length;
  if (data.dds_initialized) {
    setText(
      "ddsState",
      declaredSourceKeys.length > 0 && onlineCount === declaredSourceKeys.length
        ? "DDS 全部在线"
        : "DDS 部分在线",
    );
    setText("ddsDetail", `只读模式 · ${onlineCount}/${declaredSourceKeys.length} 数据源在线`);
  } else {
    setText("ddsState", "DDS 初始化失败");
    setText("ddsDetail", data.dds_error || "请检查网卡与 SDK2 环境");
  }

  const robotWorkspaceVisible = [...document.querySelectorAll('[data-workspace="robot"]')]
    .some((element) => !element.hidden);
  const diagnosticsVisible = [...document.querySelectorAll('[data-workspace="diagnostics"]')]
    .some((element) => !element.hidden);
  if (robotWorkspaceVisible) renderSources(sources);
  renderBatteries(data.batteries || [], data.battery || {}, sources.bms);
  if (robotWorkspaceVisible) renderOdometry(data.odometry || {}, sources.odometry);
  if (!$('voice-interaction').hidden) renderVoice(data.voice || {});
  renderControl(data.control || {});
  if (robotWorkspaceVisible) renderJoints(telemetrySourceFresh(sources, "low_state") ? data.joints || [] : []);
  if (diagnosticsVisible) renderDiagnostics(data);

  if (robotWorkspaceVisible) {
    setText("reservedSlots", telemetrySourceFresh(sources, "low_state")
      ? JSON.stringify(data.reserved_motor_slots || [], null, 2) : "--");
  }
  if (diagnosticsVisible) {
    setText("bmsRaw", data.batteries?.length
      ? JSON.stringify(data.batteries.map((item) => ({id: item.id, topic: item.topic,
        state: item.state, data: item.state?.status === "online" ? item : null})), null, 2)
      : telemetrySourceFresh(sources, "bms") ? JSON.stringify(data.battery || {}, null, 2) : "--");
    setText("mainboardRaw", telemetrySourceFresh(sources, "mainboard")
      ? JSON.stringify(data.mainboard || {}, null, 2) : "--");
  }
  window.dispatchEvent(new CustomEvent("g1:telemetry", { detail: data }));
}

function setVoiceBadge(id, label, state) {
  const badge = $(id);
  if (!badge) return;
  badge.textContent = label;
  badge.classList.remove("ok", "error", "pending");
  badge.classList.add(state);
}

function setVoiceTab(tab, focus = false) {
  const nextTab = ["llm", "asr", "tts"].includes(tab) ? tab : "llm";
  appState.voiceTab = nextTab;
  document.querySelectorAll("[data-voice-tab]").forEach((button) => {
    const active = button.dataset.voiceTab === nextTab;
    button.classList.toggle("active", active);
    button.setAttribute("aria-selected", String(active));
    button.tabIndex = active ? 0 : -1;
    if (active && focus) button.focus();
  });
  document.querySelectorAll("[data-voice-panel]").forEach((panel) => {
    const active = panel.dataset.voicePanel === nextTab;
    panel.hidden = !active;
    panel.classList.toggle("active", active);
  });
}

function setControlTab(tab, focus = false) {
  const tabs = ["mode", "motion", "arm"];
  const availableTabs = tabs.filter((name) => {
    const button = document.querySelector(`[data-control-tab="${name}"]`);
    return button && !button.hidden && button.dataset.capabilityState !== "unsupported";
  });
  const nextTab = availableTabs.includes(tab)
    ? tab
    : availableTabs.includes("mode")
      ? "mode"
      : availableTabs[0] || "mode";
  const leavingMotion = appState.controlTab === "motion" && nextTab !== "motion";
  appState.controlTab = nextTab;

  document.querySelectorAll("[data-control-tab]").forEach((button) => {
    const active = button.dataset.controlTab === nextTab;
    button.classList.toggle("active", active);
    button.setAttribute("aria-selected", String(active));
    button.tabIndex = active ? 0 : -1;
    if (active && focus) button.focus();
  });
  document.querySelectorAll("[data-control-panel]").forEach((panel) => {
    const active = panel.dataset.controlPanel === nextTab;
    panel.hidden = !active || panel.dataset.capabilityState === "unsupported";
    panel.classList.toggle("active", active);
  });

  if (leavingMotion && appState.motionEnabled) {
    disableMotionControl("已切换到其他控制功能，运动已自动停止");
  }
}

function latestAsrMessage() {
  if (capabilityParameters("audio").asr === "false") return "";
  return String(appState.lastData?.voice?.asr?.text || "").trim();
}

function normalizeCustomerApiUrl(value) {
  let normalized = String(value || "").trim().replace(/\/+$/, "");
  if (!normalized) return "";
  if (!normalized.endsWith("/chat/completions")) {
    normalized += "/chat/completions";
  }
  return normalized;
}

function activeLlmMessage() {
  return appState.llmInputMode === "asr"
    ? latestAsrMessage()
    : $("llmMessage").value.trim();
}

function setLlmInputMode(mode, focus = false) {
  const asrSupported = capabilityParameters("audio").asr !== "false";
  const nextMode = mode === "asr" && asrSupported ? "asr" : "text";
  appState.llmInputMode = nextMode;
  document.querySelectorAll("[data-llm-source]").forEach((button) => {
    const active = button.dataset.llmSource === nextMode;
    button.classList.toggle("active", active);
    button.setAttribute("aria-pressed", String(active));
  });
  document.querySelectorAll("[data-llm-input-panel]").forEach((panel) => {
    panel.hidden = panel.dataset.llmInputPanel !== nextMode;
  });
  updateLlmComposerState();
  if (focus && nextMode === "text") $("llmMessage").focus();
}

function updateLlmComposerState(voice = appState.lastData?.voice || {}) {
  const llm = voice.llm || {};
  const asr = voice.asr || {};
  const asrSupported = capabilityParameters("audio").asr !== "false";
  const asrText = asrSupported ? String(asr.text || "").trim() : "";
  const textDraft = $("llmMessage").value;
  setText("llmMessageCharCount", `${textDraft.length} / 4096`);
  const llmAsrPreview = $("llmAsrPreview");
  if (asrText) llmAsrPreview.dataset.i18nSkip = "true";
  else delete llmAsrPreview.dataset.i18nSkip;
  setText("llmAsrPreview", asrText || "尚未收到可发送的 ASR 识别结果");

  if (asrText) {
    const receivedAt = Number(asr.received_time_ms);
    const timeLabel = Number.isFinite(receivedAt) && receivedAt > 0
      ? new Date(receivedAt).toLocaleTimeString("zh-CN", { hour12: false })
      : "时间未知";
    const confidence = Number.isFinite(Number(asr.confidence))
      ? `${(Number(asr.confidence) * 100).toFixed(1)}%`
      : "--";
    setText(
      "llmAsrSourceMeta",
      `最近识别 ${timeLabel} · ${asr.language || "语言未知"} · 置信度 ${confidence}`,
    );
  } else {
    setText(
      "llmAsrSourceMeta",
      "打开 ASR 接收并对机器人说话后，可在这里直接发送识别文字。",
    );
  }

  const telemetryMode = llm.mode === "customer" ? "customer" : "builtin";
  const activeMode = appState.llmActiveMode || telemetryMode;
  const modeTransitionPending =
    appState.llmModeRequestInFlight ||
    appState.llmModeDraft !== null ||
    appState.llmModeAwaitingTelemetry !== null;
  const builtinReady =
    activeMode === "builtin" &&
    voice.chat_go_closed === false &&
    llm.builtin_api_available === true &&
    llm.builtin_response_subscribed === true;
  const customerReady =
    activeMode === "customer" &&
    voice.chat_go_closed === true &&
    llm.customer_api_available !== false &&
    llm.customer_api_configured === true;
  const interactionReady =
    !modeTransitionPending && (builtinReady || customerReady);
  const llmBusy = appState.llmChatRequestInFlight || llm.request_state === "running";
  const message = activeLlmMessage();
  $("sendLlmMessage").disabled =
    !interactionReady || llmBusy || !message;
  $("llmMessage").disabled = appState.llmChatRequestInFlight;
  $("clearLlmMessage").disabled =
    appState.llmChatRequestInFlight || textDraft.length === 0;
  $("useLatestAsr").disabled =
    !asrText || appState.llmChatRequestInFlight || modeTransitionPending;
  $("sendLatestAsrToLlm").disabled = !asrText || modeTransitionPending;
  document.querySelectorAll("[data-llm-source]").forEach((button) => {
    button.disabled =
      appState.llmChatRequestInFlight ||
      modeTransitionPending ||
      (button.dataset.llmSource === "asr" && !asrSupported);
  });
  $("speakLlmResponse").disabled = llm.mode !== "customer";
  $("speakLlmResponse").title = llm.mode === "customer"
    ? "客户模型回复后使用机器人 TTS 播报"
    : "内置笨笨同学会通过原生语音链路播报，无需重复 TTS";

  const hasResponse = Boolean(appState.lastLlmResponse.trim());
  $("copyLlmResponse").disabled = !hasResponse;
  $("speakLlmResponseNow").disabled =
    !hasResponse || !appState.voiceReady || appState.ttsBusy || llmBusy;
}

function renderVoice(voice) {
  const llm = voice.llm || {};
  const audioParameters = capabilityParameters("audio");
  const asrSupported = audioParameters.asr !== "false";
  const nativeTtsSupported = audioParameters.tts !== "false";
  const builtinLlmSupported = audioParameters.builtin_llm !== "false";
  $("voice-interaction").querySelector(".section-description").textContent = builtinLlmSupported
    ? manifestText(
        "默认使用 chat_go「笨笨同学」；也可切换客户 OpenAI 兼容 API，客户模式会自动停用 chat_go。",
        "Uses chat_go “Benben” by default; you can switch to a customer OpenAI-compatible API, which automatically disables chat_go.",
      )
    : manifestText(
        "支持本机语音识别、文本播报和音量控制；大模型互动需配置客户 API。",
        "Supports onboard speech recognition, text to speech, and volume control; AI chat requires a customer API.",
      );
  const llmMode = llm.mode === "customer" ? "customer" : "builtin";
  const chatGoOk =
    llmMode === "builtin"
      ? voice.chat_go_closed === false
      : voice.chat_go_closed === true;
  setVoiceBadge(
    "chatGoBadge",
    !builtinLlmSupported
      ? "当前产品不使用内置 chat_go"
      : llmMode === "builtin"
      ? chatGoOk
        ? `${voice.chat_go_service_name || "chat_go"} 笨笨同学已启用`
        : "chat_go 未启用"
      : chatGoOk
        ? `${voice.chat_go_service_name || "chat_go"} 已为客户模型关闭`
        : "客户模式下 chat_go 仍在运行",
    !builtinLlmSupported || chatGoOk
      ? "ok"
      : voice.initialized ? "error" : "pending",
  );

  const audioAvailable =
    (voice.vui_service_found && Number(voice.vui_service_status_raw) === 0) ||
    (voice.initialized && Number(voice.volume_api_result) === 0);
  setVoiceBadge(
    "vuiBadge",
    audioAvailable
      ? manifestText("音频接口已连接", "Audio interface connected")
      : manifestText("音频服务异常", "Audio service unavailable"),
    audioAvailable ? "ok" : voice.initialized ? "error" : "pending",
  );
  setVoiceBadge(
    "asrBadge",
    voice.asr_subscribed ? "ASR 接收已打开" : "ASR 接收已关闭",
    voice.asr_subscribed ? "ok" : voice.initialized ? "error" : "pending",
  );
  $("enableAsr").disabled =
    !asrSupported || !voice.initialized || voice.asr_subscribed || appState.asrRequestInFlight;
  $("disableAsr").disabled =
    !asrSupported || !voice.initialized || !voice.asr_subscribed || appState.asrRequestInFlight;
  const ttsBackends = new Set(String(audioParameters.tts_backends || "kokoro,unitree").split(","));
  for (const selectId of ["ttsBackend", "customerTtsBackend"]) {
    const select = $(selectId);
    for (const option of select?.options || []) {
      option.disabled = !ttsBackends.has(option.value) ||
        (option.value === "unitree" && !nativeTtsSupported);
      option.hidden = option.disabled;
    }
    if (select?.selectedOptions[0]?.disabled) select.value = [...select.options].find((option) => !option.disabled)?.value || "";
  }
  if (!appState.ttsBackendInitialized) {
    const preferredBackend = audioParameters.default_tts_backend;
    if (typeof preferredBackend === "string") {
      const preferredOption = [...$("ttsBackend").options].find(
        (option) => option.value === preferredBackend && !option.disabled,
      );
      if (preferredOption) {
        $("ttsBackend").value = preferredOption.value;
      }
      appState.ttsBackendInitialized = true;
    }
  }
  if ($("customerWakeWord")) $("customerWakeWord").disabled = !asrSupported;
  if ($("customerWakeEnabled")) $("customerWakeEnabled").disabled = !asrSupported;
  updateTtsBackendState();
  const asrFeedback = $("asrControlFeedback");
  if (voice.asr_control_error) {
    asrFeedback.textContent = `ASR 开关失败：${voice.asr_control_error}`;
    asrFeedback.className = "asr-control-feedback error";
  } else if (voice.asr_subscribed) {
    asrFeedback.textContent = voice.asr?.received
      ? "已收到 ASR 结果；关闭按钮会停止本 Web 服务接收识别消息。"
      : "ASR 接收已打开。若仍无识别结果，请在 App【设备→数据→音频→语音助手】或遥控器 L1+L2 开启唤醒模式。";
    asrFeedback.className = "asr-control-feedback success";
  } else {
    asrFeedback.textContent = "ASR 接收已关闭；TTS 与扬声器音量仍可使用。";
    asrFeedback.className = "asr-control-feedback";
  }

  setText(
    "volumeStatus",
    Number(voice.volume_pct) >= 0 ? `音量 ${integer(voice.volume_pct)}%` : "音量 --",
  );
  if (Number(voice.volume_pct) >= 0 &&
      document.activeElement !== $("volumeSlider") &&
      !appState.volumeDraft &&
      Date.now() >= appState.volumeHoldUntil &&
      !appState.volumeRequestInFlight) {
    $("volumeSlider").value = String(Math.max(0, Math.min(100, Number(voice.volume_pct))));
    setText("volumeValue", `${integer(voice.volume_pct)}%`);
  }
  const playLabels = {
    "-1": "播放状态 --",
    0: "当前未播放",
    1: "正在播放",
  };
  setText(
    "playState",
    playLabels[String(voice.play_state_raw)] ||
      `播放状态 raw ${integer(voice.play_state_raw)}`,
  );

  const asr = voice.asr || {};
  if (asrSupported && asr.received) {
    $("asrText").dataset.i18nSkip = "true";
    setText("asrText", asr.text || "识别结果为空");
    setText("asrLanguage", asr.language || "--");
    setText(
      "asrConfidence",
      Number.isFinite(Number(asr.confidence))
        ? `${(Number(asr.confidence) * 100).toFixed(1)}%`
        : "--",
    );
    setText("asrAngle", integer(asr.angle_raw));
    setText("asrSpeaker", integer(asr.speaker_id_raw));

    const key = `${asr.index}|${asr.timestamp_raw}|${asr.text}`;
    if (key !== appState.lastAsrKey) {
      appState.lastAsrKey = key;
      appState.asrHistory.unshift({
        text: asr.text || "识别结果为空",
        language: asr.language || "--",
        time: Number(asr.received_time_ms) || Date.now(),
      });
      appState.asrHistory = appState.asrHistory.slice(0, 8);
      renderAsrHistory();
    }
  }

  const tts = voice.tts || {};
  appState.voiceReady = voice.initialized === true && audioAvailable;
  $("applyVolume").disabled =
    !appState.voiceReady || appState.volumeRequestInFlight;
  appState.ttsBusy =
    tts.state === "queued" || tts.state === "running" ||
    Number(voice.play_state_raw) === 1;
  const feedback = $("ttsFeedback");
  feedback.className = "tts-feedback";
  if (tts.state === "queued") {
    feedback.textContent = `请求 #${integer(tts.request_id)} 已进入播报队列`;
    feedback.classList.add("running");
  } else if (tts.state === "running") {
    feedback.textContent = `请求 #${integer(tts.request_id)} 正在合成并播放`;
    feedback.classList.add("running");
  } else if (tts.state === "succeeded") {
    feedback.textContent = `请求 #${integer(tts.request_id)} 播报请求处理完成，请确认实际声音`;
    feedback.classList.add("success");
  } else if (tts.state === "failed") {
    feedback.textContent = `TTS 调用失败，API 返回 ${integer(tts.api_result)}`;
    if (tts.backend_error) {
      const detail = document.createElement("span");
      detail.dataset.i18nSkip = "";
      detail.textContent = ` (${tts.backend_error})`;
      feedback.appendChild(detail);
    }
    feedback.classList.add("error");
  } else if (voice.initialization_error) {
    feedback.textContent = voice.initialization_error;
    feedback.classList.add("error");
  } else if (appState.voiceReady) {
    feedback.textContent = "语音服务就绪，播报会从机器人扬声器输出";
  } else {
    feedback.textContent = "等待语音服务初始化";
  }

  renderLlm(voice, chatGoOk);
  maybeSyncCustomerVoiceConfigFromFile();
  setText("voiceRaw", JSON.stringify(voice, null, 2));
  updateTtsButton();
}

function displayLlmResponse(llm) {
  const response = String(llm.last_response || "").trim();
  if (llm.mode !== "customer" && response.toLowerCase() === "ack") {
    return "笨笨同学已接收请求（DDS ack）。当前固件不会通过 rt/api/gpt/response 返回回答文字，完整回答由机器人原生扬声器输出。";
  }
  return response;
}

function renderLlm(voice, chatGoOk) {
  const llm = voice.llm || {};
  const telemetryMode = llm.mode === "customer" ? "customer" : "builtin";
  if (
    appState.llmModeAwaitingTelemetry === null ||
    telemetryMode === appState.llmModeAwaitingTelemetry
  ) {
    appState.llmActiveMode = telemetryMode;
    if (telemetryMode === appState.llmModeAwaitingTelemetry) {
      appState.llmModeAwaitingTelemetry = null;
    }
  }
  const activeMode = appState.llmActiveMode || telemetryMode;
  const select = $("llmModeSelect");
  const builtinOption = select.querySelector('option[value="builtin"]');
  const customerOption = select.querySelector('option[value="customer"]');
  const builtinSupported = capabilityParameters("audio").builtin_llm !== "false";
  if (builtinOption) {
    builtinOption.disabled = !builtinSupported;
  }
  if (customerOption) {
    customerOption.disabled = llm.customer_api_available === false;
  }
  select.disabled = voice.initialized !== true || appState.llmModeRequestInFlight;
  if (!appState.llmModeDraft && document.activeElement !== select) {
    select.value = activeMode;
  }
  const draftMode = appState.llmModeDraft || activeMode;
  $("customerLlmConfig").hidden = draftMode !== "customer";
  $("builtinLlmHint").hidden = draftMode !== "builtin";

  if (!appState.llmModeDraft && !appState.llmConfigDirty) {
    if (document.activeElement !== $("customerLlmApiUrl")) {
      $("customerLlmApiUrl").value = llm.customer_api_url || "";
    }
    if (document.activeElement !== $("customerLlmModel")) {
      $("customerLlmModel").value = llm.customer_model || "";
    }
  }
  const keyInput = $("customerLlmApiKey");
  const keyConfigured = llm.customer_api_key_configured === true;
  keyInput.placeholder = keyConfigured
    ? "已保存到机器人配置文件；输入新 Key 可替换"
    : "无需鉴权的内网模型可留空";
  if (!appState.llmConfigDirty && document.activeElement !== keyInput) {
    keyInput.value = keyConfigured ? SAVED_API_KEY_MASK : "";
    keyInput.dataset.savedKeyMask = keyConfigured ? "true" : "false";
  }
  setText(
    "customerVoiceConfigSummary",
    `API ${llm.customer_api_configured ? "已保存" : "未配置"} · ${integer(llm.customer_qa_count || 0)} 条固定问答 · ${llm.customer_wake_enabled ? `唤醒“${llm.customer_wake_word || "未设置"}”` : "唤醒触发关闭"} · ${llm.customer_tts_backend === "kokoro" ? "Kokoro" : "Unitree TTS"}`,
  );

  const customerReady =
    activeMode === "customer" &&
    voice.chat_go_closed === true &&
    llm.customer_api_available !== false &&
    llm.customer_api_configured === true;
  const builtinReady =
    activeMode === "builtin" &&
    chatGoOk &&
    llm.builtin_api_available === true &&
    llm.builtin_response_subscribed === true;
  setText(
    "llmModeBadge",
    activeMode === "builtin"
      ? builtinReady
        ? "内置 · DDS 已连接"
        : "笨笨同学通道异常"
      : customerReady
        ? `客户模型 · ${llm.customer_model || "已接入"}`
        : "客户模型未就绪",
  );

  const modeFeedback = $("llmModeFeedback");
  modeFeedback.className = "llm-feedback";
  if (appState.llmModeRequestInFlight) {
    modeFeedback.textContent = "正在切换互动引擎并同步 chat_go 服务状态…";
    modeFeedback.classList.add("running");
  } else if (appState.llmModeAwaitingTelemetry !== null) {
    modeFeedback.textContent = "切换已受理，正在等待机器人遥测确认新模式…";
    modeFeedback.classList.add("running");
  } else if (appState.llmModeDraft && appState.llmModeDraft !== activeMode) {
    modeFeedback.textContent = appState.llmModeDraft === "customer"
      ? "客户模式尚未生效；请先保存增强配置与API，保存成功后会自动切换。"
      : "内置模式尚未生效，正在等待自动切换。";
    modeFeedback.classList.add("error");
  } else if ([
    "chat_go_enable_failed",
    "chat_go_disable_failed",
    "chat_go_switch_exception",
    "unknown_builtin_gpt_channel_error",
  ].includes(llm.last_error)) {
    modeFeedback.textContent = `互动引擎操作失败：${voiceError(llm.last_error)}`;
    modeFeedback.classList.add("error");
  } else if (builtinReady) {
    modeFeedback.textContent =
      `笨笨同学已就绪：发送 ${llm.builtin_request_topic || "rt/api/gpt/request"}，接收 ${llm.builtin_response_topic || "rt/api/gpt/response"}。`;
    modeFeedback.classList.add("success");
  } else if (customerReady) {
    modeFeedback.textContent = builtinSupported
      ? `chat_go 已关闭，客户 API 已接管：${llm.customer_model || "未命名模型"}`
      : `客户 API 已接管：${llm.customer_model || "未命名模型"}`;
    modeFeedback.classList.add("success");
  } else if (activeMode === "customer" && llm.customer_api_available === false) {
    modeFeedback.textContent = "当前构建未包含 libcurl，无法使用客户 API 模式。";
    modeFeedback.classList.add("error");
  } else if (activeMode === "builtin" && chatGoOk) {
    modeFeedback.textContent = "chat_go 已启用，但内置 GPT DDS 发布或响应订阅通道未就绪。";
    modeFeedback.classList.add("error");
  } else {
    modeFeedback.textContent = "互动引擎状态尚未就绪。";
  }

  updateLlmComposerState(voice);

  const chatFeedback = $("llmChatFeedback");
  chatFeedback.className = "llm-feedback";
  if (appState.llmChatRequestInFlight || llm.request_state === "running") {
    chatFeedback.textContent = activeMode === "builtin"
      ? `消息已发布到 ${llm.builtin_request_topic || "rt/api/gpt/request"}，等待笨笨同学 DDS 响应…`
      : "客户大模型正在生成回复…";
    chatFeedback.classList.add("running");
  } else if (llm.request_state === "failed" && llm.last_error) {
    chatFeedback.textContent = `${activeMode === "builtin" ? "笨笨同学" : "客户大模型"}互动失败：${voiceError(llm.last_error)}`;
    chatFeedback.classList.add("error");
  } else if (llm.request_state === "succeeded" && llm.last_response) {
    const builtinAck = activeMode === "builtin" &&
      String(llm.last_response).trim().toLowerCase() === "ack";
    chatFeedback.textContent = activeMode === "builtin"
      ? builtinAck
        ? `笨笨同学已接收请求 · DDS ack · status ${integer(llm.response_status_code)}`
        : `已收到笨笨同学响应 · status ${integer(llm.response_status_code)}`
      : llm.last_response_source === "qa"
        ? "已命中本地固定问答库，未调用客户大模型 API。"
        : "客户大模型回复成功。";
    chatFeedback.classList.add("success");
  } else if (builtinReady) {
    chatFeedback.textContent = appState.llmInputMode === "asr"
      ? "笨笨同学已就绪，将通过 DDS 发送最近一次 ASR 文字。"
      : "笨笨同学已就绪，可直接输入文字；Enter 发送，Shift + Enter 换行。";
    chatFeedback.classList.add("success");
  } else if (customerReady) {
    chatFeedback.textContent = appState.llmInputMode === "asr"
      ? "客户大模型已就绪，将发送最近一次 ASR 识别结果。"
      : "客户大模型已就绪，可直接输入文字；Enter 发送，Shift + Enter 换行。";
    chatFeedback.classList.add("success");
  } else {
    chatFeedback.textContent = "输入草稿会保留；互动引擎就绪后即可发送。";
  }

  if (llm.last_response) {
    appState.lastLlmResponse = displayLlmResponse(llm);
    $("llmResponse").textContent = appState.lastLlmResponse;
  }
  updateLlmComposerState(voice);
}

async function handleLlmModeChange() {
  const mode = $("llmModeSelect").value;
  appState.llmModeDraft = mode;
  $("customerLlmConfig").hidden = mode !== "customer";
  $("builtinLlmHint").hidden = mode !== "builtin";
  updateLlmComposerState();
  if (mode === appState.llmActiveMode && appState.llmModeAwaitingTelemetry === null) {
    appState.llmModeDraft = null;
    return;
  }
  await applyLlmMode(mode);
}

function markLlmConfigDirty() {
  appState.llmConfigDirty = true;
  appState.customerVoiceConfigDirty = true;
  const feedback = $("customerVoiceConfigFeedback");
  feedback.className = "llm-feedback";
  feedback.textContent = "API 或增强配置有未保存修改。";
  updateLlmComposerState();
}

function dedupeCustomerQaEntries(entries) {
  if (!Array.isArray(entries)) return [];
  const unique = [];
  const indexByQuestion = new Map();
  entries.forEach((entry) => {
    const question = String(entry?.question || "").replace(/[\r\n]+/g, " ").trim();
    const answer = String(entry?.answer || "").trim();
    if (!question || !answer) return;
    if (indexByQuestion.has(question)) {
      unique[indexByQuestion.get(question)] = { question, answer };
      return;
    }
    indexByQuestion.set(question, unique.length);
    unique.push({ question, answer });
  });
  return unique;
}

function formatCustomerQaEntries(entries) {
  return dedupeCustomerQaEntries(entries)
    .map((entry) => `${entry.question} => ${entry.answer.replace(/\r?\n/g, "\\n")}`)
    .join("\n");
}

function parseCustomerQaEntries(text) {
  const entries = [];
  String(text || "").split(/\r?\n/).forEach((rawLine, index) => {
    const line = rawLine.trim();
    if (!line) return;
    const separator = line.indexOf("=>");
    if (separator <= 0 || separator >= line.length - 2) {
      throw new Error(`固定问答第 ${index + 1} 行格式应为“问题 => 回答”`);
    }
    const question = line.slice(0, separator).trim();
    const answer = line.slice(separator + 2).trim().replace(/\\n/g, "\n");
    if (!question || !answer) {
      throw new Error(`固定问答第 ${index + 1} 行不能为空`);
    }
    entries.push({ question, answer });
  });
  return dedupeCustomerQaEntries(entries);
}

function markCustomerVoiceConfigDirty() {
  appState.customerVoiceConfigDirty = true;
  const feedback = $("customerVoiceConfigFeedback");
  feedback.className = "llm-feedback";
  feedback.textContent = "增强配置与 API 有未保存修改。";
}

function maybeSyncCustomerVoiceConfigFromFile() {
  const dialog = $("customerConfigFileDialog");
  const now = Date.now();
  if (
    appState.customerVoiceConfigRequestInFlight ||
    appState.customerVoiceConfigDirty ||
    appState.llmConfigDirty ||
    (dialog && dialog.open) ||
    now - appState.lastCustomerConfigSyncAt < 2000
  ) {
    return;
  }
  const customerVisible =
    appState.llmActiveMode === "customer" || $("llmModeSelect").value === "customer";
  if (!customerVisible) return;
  appState.lastCustomerConfigSyncAt = now;
  loadCustomerVoiceConfig(true);
}

async function loadCustomerVoiceConfig(force = false) {
  if (appState.customerVoiceConfigRequestInFlight) return;
  if (appState.customerVoiceConfigLoaded && !force) return;
  appState.customerVoiceConfigRequestInFlight = true;
  const feedback = $("customerVoiceConfigFeedback");
  try {
    const response = await fetch("/api/voice/llm/customer-config", { cache: "no-store" });
    const result = await response.json();
    if (!response.ok || !result.accepted) {
      throw new Error(result.error || `HTTP ${response.status}`);
    }
    appState.customerConfigPersistenceAvailable =
      Object.prototype.hasOwnProperty.call(result, "config_path");
    appState.customerQaReplaceAvailable = result.qa_delete_semantics === true;
    $("saveCustomerVoiceConfig").disabled = !appState.customerQaReplaceAvailable;
    $("openCustomerConfigFile").disabled = !appState.customerQaReplaceAvailable;
    $("saveCustomerConfigFile").disabled = !appState.customerQaReplaceAvailable;
    const apiFieldsAvailable = Object.prototype.hasOwnProperty.call(result, "api_url") ||
      Object.prototype.hasOwnProperty.call(result, "model") ||
      Object.prototype.hasOwnProperty.call(result, "api_key_configured");
    if (apiFieldsAvailable && (!appState.llmConfigDirty || force)) {
      $("customerLlmApiUrl").value = result.api_url || "";
      $("customerLlmProxyUrl").value = result.proxy_url || "";
      $("customerLlmModel").value = result.model || "";
      const keyInput = $("customerLlmApiKey");
      keyInput.value = result.api_key_configured === true ? SAVED_API_KEY_MASK : "";
      keyInput.dataset.savedKeyMask = result.api_key_configured === true ? "true" : "false";
      appState.llmConfigDirty = false;
    }
    if (!appState.customerVoiceConfigDirty || force) {
      $("customerRolePrompt").value = result.role_prompt || "";
      $("customerWakeWord").value = result.wake_word || "";
      $("customerWakeEnabled").checked = result.wake_enabled === true;
      $("customerTtsBackend").value = result.tts_backend === "kokoro" ? "kokoro" : "unitree";
      $("customerQaPairs").value = formatCustomerQaEntries(result.qa_entries);
      appState.customerVoiceConfigDirty = false;
    }
    appState.customerVoiceConfigLoaded = true;
    appState.lastCustomerConfigSyncAt = Date.now();
    feedback.className = "llm-feedback success";
    feedback.textContent = !appState.customerQaReplaceAvailable
      ? `固定问答已读取，但当前后端尚未加载删除修复；为防止删除项被旧配置重新合并，保存按钮已禁用，请重启当前 Web 服务后再保存。`
      : apiFieldsAvailable
        ? `配置文件已实时同步 · API ${result.api_url && result.model ? "已保存" : "未填写"} · Key ${result.api_key_configured ? "已保存" : "未保存"} · 固定问答 ${dedupeCustomerQaEntries(result.qa_entries).length} 条`
        : `增强配置已加载 · 固定问答 ${dedupeCustomerQaEntries(result.qa_entries).length} 条`;
  } catch (error) {
    feedback.className = "llm-feedback error";
    feedback.textContent = `增强配置读取失败：${voiceError(error.message)}`;
  } finally {
    appState.customerVoiceConfigRequestInFlight = false;
  }
}

async function saveCustomerVoiceConfig() {
  if (appState.customerVoiceConfigRequestInFlight) return;
  if (!appState.customerQaReplaceAvailable) {
    const feedback = $("customerVoiceConfigFeedback");
    feedback.className = "llm-feedback error";
    feedback.textContent = "当前后端尚未加载固定回答删除修复，已阻止保存；请先重启当前 Web 服务。";
    return;
  }
  const feedback = $("customerVoiceConfigFeedback");
  let qaEntries = [];
  try {
    qaEntries = parseCustomerQaEntries($("customerQaPairs").value);
  } catch (error) {
    feedback.className = "llm-feedback error";
    feedback.textContent = error.message;
    return;
  }

  const apiUrl = $("customerLlmApiUrl").value.trim();
  const proxyUrl = $("customerLlmProxyUrl").value.trim();
  const model = $("customerLlmModel").value.trim();
  const keyInput = $("customerLlmApiKey");
  const visibleApiKey = keyInput.value;
  const savedKeyMask =
    visibleApiKey === SAVED_API_KEY_MASK &&
    keyInput.dataset.savedKeyMask === "true";
  const apiKey = savedKeyMask ? "" : visibleApiKey;
  const currentLlm = appState.lastData?.voice?.llm || {};
  const preserveApiKey =
    savedKeyMask ||
    (apiKey.length === 0 &&
     currentLlm.customer_api_key_configured === true &&
     normalizeCustomerApiUrl(apiUrl) ===
       normalizeCustomerApiUrl(currentLlm.customer_api_url || ""));

  appState.customerVoiceConfigRequestInFlight = true;
  $("saveCustomerVoiceConfig").disabled = true;
  feedback.className = "llm-feedback running";
  feedback.textContent = "正在保存 API、角色、问答库、唤醒短语与 TTS 配置…";
  try {
    const response = await fetch("/api/voice/llm/customer-config", {
      method: "POST",
      headers: sessionHeaders({ "Content-Type": "application/json" }),
      body: JSON.stringify({
        api_url: apiUrl,
        proxy_url: proxyUrl,
        api_key: apiKey,
        preserve_api_key: preserveApiKey,
        model,
        role_prompt: $("customerRolePrompt").value.trim(),
        wake_word: $("customerWakeWord").value.trim(),
        wake_enabled: $("customerWakeEnabled").checked,
        tts_backend: $("customerTtsBackend").value,
        qa_entries: qaEntries,
      }),
    });
    const result = await response.json();
    if (!response.ok || !result.accepted) {
      throw new Error(result.error || `HTTP ${response.status}`);
    }
    const savedQaEntries = dedupeCustomerQaEntries(result.qa_entries);
    $("customerQaPairs").value = formatCustomerQaEntries(savedQaEntries);
    $("customerLlmApiUrl").value = result.api_url || "";
    $("customerLlmProxyUrl").value = result.proxy_url || "";
    $("customerLlmModel").value = result.model || "";
    keyInput.value = result.api_key_configured === true ? SAVED_API_KEY_MASK : "";
    keyInput.dataset.savedKeyMask = result.api_key_configured === true ? "true" : "false";
    appState.customerVoiceConfigLoaded = true;
    appState.customerVoiceConfigDirty = false;
    appState.llmConfigDirty = false;
    appState.lastCustomerConfigSyncAt = Date.now();
    feedback.className = "llm-feedback success";
    feedback.textContent = `增强配置与 API 已保存 · 固定问答 ${savedQaEntries.length} 条 · TTS ${result.tts_backend === "kokoro" ? "Kokoro" : "Unitree"}`;
    if ($("llmModeSelect").value === "customer" && appState.llmActiveMode !== "customer") {
      await applyLlmMode("customer");
    }
  } catch (error) {
    feedback.className = "llm-feedback error";
    feedback.textContent = `增强配置与 API 保存失败：${voiceError(error.message)}`;
  } finally {
    appState.customerVoiceConfigRequestInFlight = false;
    $("saveCustomerVoiceConfig").disabled = false;
  }
}

function customerConfigDocument(result) {
  return JSON.stringify({
    api_url: result.api_url || "",
    proxy_url: result.proxy_url || "",
    model: result.model || "",
    api_key: result.api_key_configured === true ? SAVED_API_KEY_MASK : "",
    role_prompt: result.role_prompt || "",
    wake_word: result.wake_word || "",
    wake_enabled: result.wake_enabled === true,
    tts_backend: result.tts_backend === "unitree" ? "unitree" : "kokoro",
    qa_entries: dedupeCustomerQaEntries(result.qa_entries),
  }, null, 2);
}

async function reloadCustomerConfigFile(openDialog = false) {
  const dialog = $("customerConfigFileDialog");
  const feedback = $("customerConfigFileFeedback");
  feedback.className = "control-dialog-feedback";
  feedback.textContent = "正在读取机器人配置文件…";
  try {
    const response = await fetch("/api/voice/llm/customer-config", { cache: "no-store" });
    const result = await response.json();
    if (!response.ok || !result.accepted) {
      throw new Error(result.error || `HTTP ${response.status}`);
    }
    if (!Object.prototype.hasOwnProperty.call(result, "config_path")) {
      throw new Error("customer_config_file_api_unavailable");
    }
    $("customerConfigFilePath").value = result.config_path || "config/customer_voice.json";
    $("customerConfigFileEditor").value = customerConfigDocument(result);
    feedback.className = "control-dialog-feedback success";
    feedback.textContent = `已加载配置文件 · API Key ${result.api_key_configured ? "已保存（掩码显示）" : "未保存"}`;
    if (openDialog && !dialog.open) dialog.showModal();
  } catch (error) {
    feedback.className = "control-dialog-feedback error";
    feedback.textContent = `配置文件读取失败：${voiceError(error.message)}`;
    if (openDialog && !dialog.open) dialog.showModal();
  }
}

async function openCustomerConfigFile() {
  if (!appState.customerQaReplaceAvailable) {
    const feedback = $("customerVoiceConfigFeedback");
    feedback.className = "llm-feedback error";
    feedback.textContent = "当前后端尚未加载配置文件实时同步/替换版本，请先重启当前 Web 服务。";
    return;
  }
  await reloadCustomerConfigFile(true);
}

async function saveCustomerConfigFile() {
  const feedback = $("customerConfigFileFeedback");
  if (!appState.customerQaReplaceAvailable) {
    feedback.className = "control-dialog-feedback error";
    feedback.textContent = "当前后端尚未加载固定回答删除修复，已阻止写文件；请先重启当前 Web 服务。";
    return;
  }
  let documentConfig;
  try {
    documentConfig = JSON.parse($("customerConfigFileEditor").value);
    if (!documentConfig || typeof documentConfig !== "object" || Array.isArray(documentConfig)) {
      throw new Error("配置文件必须是 JSON 对象");
    }
    ["api_url", "model", "api_key", "role_prompt", "wake_word", "tts_backend"].forEach((field) => {
      if (typeof documentConfig[field] !== "string") {
        throw new Error(`${field} 必须是字符串`);
      }
    });
    if (typeof documentConfig.wake_enabled !== "boolean") {
      throw new Error("wake_enabled 必须是 true 或 false");
    }
    if (!Array.isArray(documentConfig.qa_entries)) {
      throw new Error("qa_entries 必须是数组");
    }
    documentConfig.qa_entries.forEach((entry, index) => {
      if (!entry || typeof entry !== "object" ||
          typeof entry.question !== "string" || typeof entry.answer !== "string") {
        throw new Error(`qa_entries[${index}] 必须包含字符串 question 和 answer`);
      }
    });
    if (!["kokoro", "unitree"].includes(documentConfig.tts_backend)) {
      throw new Error("tts_backend 只能是 kokoro 或 unitree");
    }
  } catch (error) {
    feedback.className = "control-dialog-feedback error";
    feedback.textContent = `JSON 格式错误：${error.message}`;
    return;
  }

  const visibleKey = typeof documentConfig.api_key === "string" ? documentConfig.api_key : "";
  const preserveApiKey = visibleKey === SAVED_API_KEY_MASK;
  $("saveCustomerConfigFile").disabled = true;
  feedback.className = "control-dialog-feedback running";
  feedback.textContent = "正在原子保存配置文件…";
  try {
    const response = await fetch("/api/voice/llm/customer-config", {
      method: "POST",
      headers: sessionHeaders({ "Content-Type": "application/json" }),
      body: JSON.stringify({
        api_url: String(documentConfig.api_url || "").trim(),
        proxy_url: String(documentConfig.proxy_url || "").trim(),
        api_key: preserveApiKey ? "" : visibleKey,
        preserve_api_key: preserveApiKey,
        model: String(documentConfig.model || "").trim(),
        role_prompt: String(documentConfig.role_prompt || ""),
        wake_word: String(documentConfig.wake_word || "").trim(),
        wake_enabled: documentConfig.wake_enabled === true,
        tts_backend: documentConfig.tts_backend,
        qa_entries: dedupeCustomerQaEntries(documentConfig.qa_entries),
      }),
    });
    const result = await response.json();
    if (!response.ok || !result.accepted) {
      throw new Error(result.error || `HTTP ${response.status}`);
    }
    $("customerConfigFileEditor").value = customerConfigDocument(result);
    $("customerConfigFilePath").value = result.config_path || "config/customer_voice.json";
    feedback.className = "control-dialog-feedback success";
    feedback.textContent = "配置文件已保存；新 API/Key 已覆盖旧值并立即更新运行时配置。";
    appState.customerVoiceConfigLoaded = false;
    appState.customerVoiceConfigDirty = false;
    appState.llmConfigDirty = false;
    await loadCustomerVoiceConfig(true);
  } catch (error) {
    feedback.className = "control-dialog-feedback error";
    feedback.textContent = `配置文件保存失败：${voiceError(error.message)}`;
  } finally {
    $("saveCustomerConfigFile").disabled = false;
  }
}

async function applyLlmMode(mode = $("llmModeSelect").value) {
  if (appState.llmModeRequestInFlight) return false;
  appState.llmModeRequestInFlight = true;
  $("llmModeSelect").disabled = true;
  const feedback = $("llmModeFeedback");
  feedback.className = "llm-feedback running";
  feedback.textContent = mode === "customer"
    ? "正在关闭 chat_go，并使用已保存的客户 API 自动切换…"
    : "正在启用 chat_go 笨笨同学…";
  try {
    const response = await fetch("/api/voice/llm/mode", {
      method: "POST",
      headers: sessionHeaders({ "Content-Type": "application/json" }),
      body: JSON.stringify({ mode }),
    });
    const result = await response.json();
    if (!response.ok || !result.accepted) {
      throw new Error(result.error || `HTTP ${response.status}`);
    }
    appState.llmModeDraft = null;
    appState.llmActiveMode = mode;
    appState.llmModeAwaitingTelemetry = mode;
    feedback.className = "llm-feedback success";
    feedback.textContent = mode === "customer"
      ? "客户大模型已自动接管；当前使用最后一次保存的增强配置与 API。"
      : "chat_go 笨笨同学已自动启用，文本与 ASR 可通过 DDS 直接互动。";
    return true;
  } catch (error) {
    appState.llmModeDraft = mode;
    feedback.className = "llm-feedback error";
    feedback.textContent = mode === "customer" && error.message === "customer_api_not_configured"
      ? "客户 API 尚未保存；请填写后点击“保存增强配置与API”，保存成功后会自动切换到客户大模型。"
      : `互动引擎自动切换失败：${voiceError(error.message)}`;
    return false;
  } finally {
    appState.llmModeRequestInFlight = false;
    $("llmModeSelect").disabled = false;
    updateLlmComposerState();
  }
}

async function speakLlmReply(text, force = false) {
  if ((!force && !$("speakLlmResponse").checked) || !text) return "";
  try {
    const response = await fetch("/api/voice/tts", {
      method: "POST",
      headers: sessionHeaders({ "Content-Type": "application/json" }),
      body: JSON.stringify({ text, speaker_id: -1 }),
    });
    const result = await response.json();
    if (!response.ok || !result.accepted) {
      throw new Error(result.error || `HTTP ${response.status}`);
    }
    return ` · 已提交机器人播报 #${result.request_id}`;
  } catch (error) {
    return ` · 播报失败：${voiceError(error.message)}`;
  }
}

async function submitLlmChat(event) {
  event.preventDefault();
  if (
    appState.llmChatRequestInFlight ||
    appState.llmModeRequestInFlight ||
    appState.llmModeDraft !== null ||
    appState.llmModeAwaitingTelemetry !== null
  ) return;
  const message = activeLlmMessage();
  if (!message) return;
  const sourceLabel = appState.llmInputMode === "asr" ? "最近 ASR" : "键盘文本";
  appState.llmChatRequestInFlight = true;
  $("sendLlmMessage").disabled = true;
  const feedback = $("llmChatFeedback");
  feedback.className = "llm-feedback running";
  const currentMode = appState.llmActiveMode ||
    (appState.lastData?.voice?.llm?.mode === "customer"
      ? "customer"
      : "builtin");
  feedback.textContent = currentMode === "builtin"
    ? `正在通过 rt/api/gpt/request 发送${sourceLabel}…`
    : `正在发送${sourceLabel}并调用客户大模型…`;
  try {
    const response = await fetch("/api/voice/llm/chat", {
      method: "POST",
      headers: sessionHeaders({ "Content-Type": "application/json" }),
      body: JSON.stringify({
        mode: currentMode,
        message,
        auto_tts: currentMode === "customer" && $("speakLlmResponse").checked,
      }),
    });
    const result = await response.json();
    if (!response.ok || !result.accepted) {
      throw new Error(result.error || `HTTP ${response.status}`);
    }
    const resultMode = result.mode === "customer" ? "customer" : "builtin";
    if (result.pending) {
      feedback.className = "llm-feedback running";
      feedback.textContent =
        `请求 #${result.request_id} 已发布，等待 rt/api/gpt/response 返回笨笨同学反馈…`;
      return;
    }
    appState.lastLlmResponse = result.response ||
      (resultMode === "builtin"
        ? "已收到笨笨同学响应，但响应中没有可显示的文本。"
        : "客户大模型返回了空回复");
    $("llmResponse").textContent = appState.lastLlmResponse;
    updateLlmComposerState();
    const speakResult = resultMode === "customer"
      ? result.tts_request_id
        ? ` · 已自动提交机器人播报 #${result.tts_request_id}`
        : result.tts_error
          ? ` · 自动播报失败：${voiceError(result.tts_error)}`
          : ""
      : "";
    feedback.className = "llm-feedback success";
    feedback.textContent = resultMode === "builtin"
      ? "已收到笨笨同学反馈；原生 chat_go 负责语音播报。"
      : result.response_source === "qa"
        ? `命中本地固定问答，未调用模型 API${speakResult}`
        : `客户大模型回复成功${speakResult}`;
  } catch (error) {
    feedback.className = "llm-feedback error";
    feedback.textContent = `大模型互动失败：${voiceError(error.message)}`;
  } finally {
    appState.llmChatRequestInFlight = false;
    updateLlmComposerState();
  }
}

async function copyLlmResponse() {
  if (!appState.lastLlmResponse) return;
  const feedback = $("llmChatFeedback");
  try {
    await navigator.clipboard.writeText(appState.lastLlmResponse);
    feedback.className = "llm-feedback success";
    feedback.textContent = "大模型回复已复制到剪贴板。";
  } catch (error) {
    feedback.className = "llm-feedback error";
    feedback.textContent = "复制失败，请手动选择回复文字。";
  }
}

async function speakCurrentLlmResponse() {
  if (!appState.lastLlmResponse) return;
  const feedback = $("llmChatFeedback");
  feedback.className = "llm-feedback running";
  feedback.textContent = "正在提交大模型回复到机器人扬声器…";
  const result = await speakLlmReply(appState.lastLlmResponse, true);
  feedback.className = result.includes("失败")
    ? "llm-feedback error"
    : "llm-feedback success";
  feedback.textContent = result ? result.replace(/^ · /, "") : "播报请求未提交。";
}

function renderAsrHistory() {
  const history = $("asrHistory");
  history.replaceChildren();
  if (appState.asrHistory.length === 0) {
    const empty = document.createElement("li");
    empty.className = "empty-history";
    empty.textContent = "尚未收到 ASR 结果";
    history.append(empty);
    return;
  }
  appState.asrHistory.forEach((item) => {
    const row = document.createElement("li");
    const time = document.createElement("time");
    time.textContent = new Date(item.time).toLocaleTimeString(
      window.UiI18n?.language === "en" ? "en-US" : "zh-CN",
      { hour12: false },
    );
    const text = document.createElement("span");
    text.dataset.i18nSkip = "true";
    text.textContent = item.text;
    const language = document.createElement("small");
    language.dataset.i18nSkip = "true";
    language.textContent = item.language;
    row.append(time, text, language);
    history.append(row);
  });
}

function updateTtsBackendState() {
  const kokoro = $("ttsBackend").value === "kokoro";
  $("ttsSpeaker").disabled = kokoro;
  if (kokoro) $("ttsSpeaker").value = "-1";
}

function updateTtsButton() {
  const text = $("ttsText").value.trim();
  const button = $("ttsSubmit");
  button.disabled = !appState.voiceReady || appState.ttsBusy || !text;
  if (appState.ttsBusy) {
    setText("ttsSubmitLabel", "TTS 正在处理");
  } else if (!appState.voiceReady) {
    setText("ttsSubmitLabel", "语音服务未就绪");
  } else {
    setText("ttsSubmitLabel", "发送到机器人扬声器");
  }
}

async function submitTts(event) {
  event.preventDefault();
  const text = $("ttsText").value.trim();
  if (!text || !appState.voiceReady || appState.ttsBusy) return;

  const ttsBackend = $("ttsBackend").value;
  const speakerId = ttsBackend === "kokoro" ? -1 : Number($("ttsSpeaker").value);
  appState.ttsBusy = true;
  updateTtsButton();
  const feedback = $("ttsFeedback");
  feedback.className = "tts-feedback running";
  feedback.textContent = "正在提交 TTS 请求…";

  try {
    const response = await fetch("/api/voice/tts", {
      method: "POST",
      headers: sessionHeaders({ "Content-Type": "application/json" }),
      body: JSON.stringify({ text, speaker_id: speakerId, tts_backend: ttsBackend }),
    });
    const result = await response.json();
    if (!response.ok || !result.accepted) {
      throw new Error(result.error || `HTTP ${response.status}`);
    }
    const backendLabel = result.tts_backend === "kokoro" ? "Kokoro 本地低延迟" : "Unitree 原生 TTS";
    const speakerLabel = Number(result.speaker_id) === -1
      ? "中英文自动"
      : `speaker ${result.speaker_id}`;
    feedback.textContent = `请求 #${result.request_id} 已进入播报队列 · ${backendLabel} · ${speakerLabel}`;
  } catch (error) {
    appState.ttsBusy = false;
    feedback.className = "tts-feedback error";
    feedback.textContent = `TTS 提交失败：${voiceError(error.message)}`;
    updateTtsButton();
  }
}

const voiceErrorLabels = {
  voice_not_ready: "语音服务未就绪",
  audio_capability_unavailable: "当前机器人音频输出能力不可用",
  audio_asr_unavailable: "当前机器人不提供 ASR 音频能力",
  invalid_volume: "音量必须在 0 到 100 之间",
  volume_api_error: "机器人音量接口调用失败",
  invalid_speaker_id: "发音人参数无效",
  local_tts_unavailable: "电脑端未接入 Kokoro，请选择 Unitree 原生 TTS",
  pc_session_changed: "连接会话已变化，请刷新页面后重试",
  pc_not_connected: "请先连接 G1 机器人",
  invalid_tts_backend: "TTS 引擎无效，请选择 Kokoro 或 Unitree",
  mixed_language_requires_auto: "中英文混合请使用“自动识别并分段”发音模式",
  speaker_language_mismatch: "所选发音人与文本语言不匹配",
  duplicate_tts_request: "相同文本刚刚已提交，已阻止重复播报",
  tts_busy: "上一条 TTS 正在提交",
  audio_busy: "机器人扬声器正在播放，请等待结束",
  invalid_utf8: "文本编码无效",
  invalid_llm_mode: "大模型互动模式无效",
  llm_mode_mismatch: "互动模式刚刚发生变化，请确认当前模式后重试",
  invalid_customer_api_url: "客户接口地址必须是有效的 HTTP 或 HTTPS 地址",
  invalid_customer_proxy_url: "客户 API 代理必须是有效的 HTTP 或 HTTPS 地址",
  invalid_customer_model: "客户模型名称不能为空或过长",
  customer_api_key_too_long: "客户接口密钥过长",
  customer_api_key_endpoint_changed: "API 地址已改变，不能复用旧 Key；请输入新 Key 或明确留空",
  customer_role_too_long: "角色提示词过长",
  customer_wake_word_too_long: "唤醒短语过长",
  customer_wake_word_empty: "启用唤醒触发前请先填写唤醒短语",
  invalid_customer_tts_backend: "客户 TTS 后端无效",
  customer_qa_too_many_entries: "固定问答最多 100 条",
  customer_qa_empty_entry: "固定问答的问题和回答都不能为空",
  customer_qa_entry_too_long: "固定问答单条内容过长",
  customer_config_invalid_json: "客户配置文件格式无效",
  customer_api_config_invalid: "配置文件中的客户 API 地址、模型或 Key 无效",
  customer_config_permissions_failed: "无法将客户配置文件权限收紧为仅当前用户可读写",
  customer_config_file_api_unavailable: "后端尚未加载新版客户配置接口；重启当前 Web 服务后即可打开配置文件编辑器",
  customer_config_open_failed: "无法创建客户配置文件",
  customer_config_write_failed: "写入客户增强配置文件失败",
  customer_config_save_failed: "保存客户增强配置失败",
  local_tts_unavailable: "Kokoro 本地 TTS 服务不可用",
  customer_api_unavailable: "当前构建未提供客户接口调用能力",
  customer_api_not_configured: "客户接口尚未配置",
  customer_llm_not_active: "当前未启用客户大模型",
  builtin_llm_not_active: "内置笨笨同学当前未启用",
  builtin_llm_busy: "上一条笨笨同学请求仍在等待响应",
  builtin_gpt_channel_unavailable: "内置 GPT DDS 发布或响应订阅通道不可用",
  builtin_gpt_publish_failed: "向 rt/api/gpt/request 发布消息失败",
  builtin_gpt_response_timeout: "等待 rt/api/gpt/response 超过 45 秒",
  unknown_builtin_gpt_channel_error: "初始化内置 GPT DDS 通道时发生未知错误",
  customer_api_transport_init_failed: "客户接口网络组件初始化失败",
  customer_api_http_error: "客户接口返回错误状态",
  customer_api_invalid_response: "客户接口回复格式不兼容",
  chat_go_enable_failed: "无法启用 chat_go 笨笨同学",
  chat_go_disable_failed: "无法关闭 chat_go，未切换到客户模型",
  chat_go_switch_exception: "切换 chat_go 服务时发生异常",
  llm_message_empty: "发送内容不能为空",
  llm_message_too_long: "发送内容超过 4096 字节",
};

function voiceError(error) {
  if (String(error || "").startsWith("builtin_gpt_response_error_")) {
    return `笨笨同学 DDS 响应失败，状态码 ${String(error).split("_").pop()}`;
  }
  return voiceErrorLabels[error] || error || "未知语音错误";
}

async function setAsrEnabled(enabled) {
  if (appState.asrRequestInFlight) return;
  appState.asrRequestInFlight = true;
  const feedback = $("asrControlFeedback");
  feedback.className = "asr-control-feedback running";
  feedback.textContent = enabled ? "正在打开 ASR 接收…" : "正在关闭 ASR 接收…";
  try {
    const response = await fetch("/api/voice/asr", {
      method: "POST",
      headers: sessionHeaders({ "Content-Type": "application/json" }),
      body: JSON.stringify({ enabled }),
    });
    const result = await response.json();
    if (!response.ok || !result.accepted) {
      throw new Error(result.error || `HTTP ${response.status}`);
    }
    feedback.className = "asr-control-feedback success";
    feedback.textContent = enabled
      ? "ASR 接收已打开；请说话测试。"
      : "ASR 接收已关闭。";
  } catch (error) {
    feedback.className = "asr-control-feedback error";
    feedback.textContent = `ASR 开关失败：${voiceError(error.message)}`;
  } finally {
    appState.asrRequestInFlight = false;
  }
}

async function applyVolume() {
  if (appState.volumeRequestInFlight) return;
  if (!appState.voiceReady) {
    appState.volumeDraft = false;
    return;
  }
  const volume = Number($("volumeSlider").value);
  appState.volumeRequestInFlight = true;
  $("applyVolume").disabled = true;
  const feedback = $("volumeFeedback");
  feedback.className = "volume-feedback running";
  feedback.textContent = `正在设置音量 ${volume}%…`;
  try {
    const response = await fetch("/api/voice/volume", {
      method: "POST",
      headers: sessionHeaders({ "Content-Type": "application/json" }),
      body: JSON.stringify({ volume }),
    });
    const result = await response.json();
    if (!response.ok || !result.accepted) {
      throw new Error(result.error || `HTTP ${response.status}`);
    }
    feedback.className = "volume-feedback success";
    feedback.textContent = `机器人扬声器音量已设置为 ${result.volume}%`;
    $("volumeSlider").value = String(result.volume);
    setText("volumeValue", `${result.volume}%`);
    appState.volumeHoldUntil = Date.now() + 2000;
  } catch (error) {
    feedback.className = "volume-feedback error";
    feedback.textContent = `音量设置失败：${voiceError(error.message)}`;
  } finally {
    appState.volumeRequestInFlight = false;
    appState.volumeDraft = false;
    $("applyVolume").disabled = !appState.voiceReady;
  }
}

const fsmNames = {
  0: "零力矩",
  1: "阻尼",
  2: "位控下蹲",
  3: "位控落座",
  4: "锁定站立",
  500: "常规运控",
  501: "常规运控 · 3DoF 腰",
  701: "躺起",
  702: "姿态切换",
  706: "平衡下蹲",
  801: "走跑运控",
  802: "走跑运控",
};

function fsmDisplayName(fsmId) {
  const profileLabel = String(capabilityParameters("locomotion").state_labels || "")
    .split(";")
    .map((entry) => entry.split(":"))
    .find(([id]) => Number(id) === Number(fsmId))?.slice(1).join(":");
  if (profileLabel) {
    const [zh, en = zh] = profileLabel.split("|");
    return manifestText(zh, en);
  }
  const visible = [...document.querySelectorAll(".control-command[data-fsm-id]")]
    .find((button) => !button.hidden && Number(button.dataset.fsmId) === Number(fsmId));
  return visible?.dataset.label || fsmNames[Number(fsmId)] || "未知或固件新增模式";
}

const controlErrorLabels = {
  control_not_ready: "机器人控制服务未就绪",
  invalid_request_key: "请求标识无效",
  unknown_or_disallowed_command: "该控制指令未开放",
  confirmation_required: "尚未确认执行",
  control_busy: "已有控制指令正在执行",
  sport_state_stale: "运动状态数据已过期，拒绝执行",
  robot_not_static: "机器人处于动态状态，当前禁止切换",
  mode_transition_not_allowed: "当前 FSM 不允许执行该模式切换",
  motion_active: "机器人仍在响应移动指令，请先停止",
  invalid_velocity: "速度参数无效",
  velocity_out_of_range: "速度超过当前档位或服务端上限",
  motion_fsm_not_allowed: "当前 FSM 不支持平移运动",
  invalid_speed_mode: "速度档位无效",
  motion_stop_unconfirmed: "停止尚未确认，正在重试；暂不接受新的运动指令",
  speed_mode_requires_walkrun: "高速仅允许在走跑 FSM 801/802 使用",
  motion_precondition_changed: "机器人运动状态已经变化，指令已停止",
  arm_action_fsm_not_allowed: "当前 FSM 不允许上肢动作",
  arm_action_robot_not_static: "机器人正在运动，禁止上肢动作",
  arm_action_not_available_on_firmware: "当前固件未提供该上肢动作",
  arm_action_api_unavailable: "当前固件未注册该上肢动作 API",
  arm_action_timeout: "上肢动作 RPC 请求超时",
  arm_action_invalid_parameter: "上肢动作请求参数非法",
  arm_action_service_error: "上肢动作服务内部错误",
  arm_action_occupied: "上肢控制被 arm_sdk 或其他动作占用",
  arm_action_holding: "手臂正在保持上一动作，请先恢复初始位姿或再次执行相同动作",
  arm_action_invalid_id: "当前固件不支持该动作 ID",
  arm_action_file_error: "示教动作文件不存在或加载失败",
  arm_action_name_exists: "示教动作名称已存在",
  arm_action_low_battery: "电量低于安全阈值，上肢动作已拒绝",
  arm_action_motor_error: "电机状态异常，上肢动作已拒绝",
  invalid_teach_action_name: "示教动作名称无效",
  teach_action_not_available_on_firmware: "当前固件动作列表中没有该示教动作",
  arm_action_not_supported_by_model: "当前机器人自由度配置不支持该动作",
  r1_velocity_api_rejected_127: "R1 运动服务拒绝速度请求（未公开错误码 127）",
  go2_dds_timeout: "GO2 运控 DDS 请求超时",
  go2_trajectory_point_error: "GO2 轨迹点数量无效",
  go2_action_timeout: "GO2 动作未在预期时间内完成",
  go2_state_machine_not_ready: "GO2 运动状态机尚未初始化完成",
  go2_pose_not_suitable: "GO2 当前姿态不适合执行该互动动作",
  sdk_api_error: "SDK 控制接口返回错误",
  fsm_confirmation_timeout: "SDK 已响应，但未确认目标 FSM",
};

function controlError(error) {
  return controlErrorLabels[error] || error || "未知控制错误";
}

function renderArmPresetActions(control) {
  const buttons = document.querySelectorAll(
    ".control-command[data-category=\"arm_action\"][data-command=\"execute\"]",
  );
  const hint = $("armActionHint");
  let firmwareIds = null;
  if (Number(control.action_list_api_result) === 0 && control.action_list_raw) {
    try {
      const root = JSON.parse(control.action_list_raw);
      if (Array.isArray(root) && Array.isArray(root[0])) {
        firmwareIds = new Set(
          root[0]
            .filter((action) => action && Number.isInteger(Number(action.id)))
            .map((action) => String(Number(action.id))),
        );
      }
    } catch (error) {
      firmwareIds = null;
    }
  }

  let visibleCount = 0;
  buttons.forEach((button) => {
    const profileAllowed = button.dataset.profileAllowed !== "false";
    const firmwareAllowed =
      firmwareIds === null || firmwareIds.has(button.dataset.argument);
    button.hidden = !profileAllowed || !firmwareAllowed;
    if (!button.hidden) visibleCount += 1;
  });

  if (!hint) return;
  if (firmwareIds !== null) {
    hint.textContent =
      "固件 GetActionList 当前返回 " + firmwareIds.size +
      " 个预设动作，页面开放 " + visibleCount +
      " 个；执行前请确认机器人可靠支撑且周围无人。";
  } else if (Number(control.action_list_api_result) !== 0) {
    hint.textContent =
      "读取固件预设动作失败，API " +
      integer(control.action_list_api_result) +
      "；已按当前产品白名单显示，提交时后端仍会再次校验。";
  } else {
    hint.textContent = "动作执行前请确认机器人已可靠支撑，周围无人和障碍物。";
  }
}

function renderTeachActions(control) {
  const select = $("teachActionSelect");
  const hint = $("teachActionHint");
  let actions = [];
  if (Number(control.action_list_api_result) === 0 && control.action_list_raw) {
    try {
      const root = JSON.parse(control.action_list_raw);
      if (Array.isArray(root) && Array.isArray(root[1])) {
        actions = root[1]
          .filter((action) => action && typeof action.name === "string" && action.name)
          .map((action) => ({
            name: action.name,
            time: Number.isFinite(Number(action.time)) ? Number(action.time) : null,
          }));
      }
    } catch (error) {
      actions = [];
    }
  }

  const key = JSON.stringify(actions);
  if (key !== appState.teachActionsKey) {
    const previous = select.value;
    select.replaceChildren();
    if (actions.length === 0) {
      const option = document.createElement("option");
      option.value = "";
      option.textContent = "当前固件未返回示教动作";
      select.append(option);
    } else {
      actions.forEach((action) => {
        const option = document.createElement("option");
        option.value = action.name;
        option.textContent =
          action.time === null
            ? action.name
            : `${action.name} · ${number(action.time, 1)} s`;
        select.append(option);
      });
      if (actions.some((action) => action.name === previous)) {
        select.value = previous;
      }
    }
    appState.teachActionsKey = key;
  }

  const hasActions = actions.length > 0;
  select.disabled = !hasActions;
  hint.className = `teach-action-hint${hasActions ? " success" : ""}`;
  hint.textContent = hasActions
    ? `已从固件读取 ${actions.length} 个示教动作；名称区分大小写，执行前仍需二次确认。`
    : Number(control.action_list_api_result) === 0
      ? "当前固件动作列表中没有示教动作，请先通过支持的示教入口录制并保存。"
      : `读取固件动作列表失败，API ${integer(control.action_list_api_result)}。`;
}

function renderControl(control) {
  appState.controlData = control;
  const sportFresh = control.sport_state_received === true &&
    Number.isFinite(control.sport_state_age_ms) &&
    control.sport_state_age_ms >= 0 && control.sport_state_age_ms <= 1000;
  const nextMotionFsmFamily = motionFsmFamily(control);
  if (
    nextMotionFsmFamily &&
    (nextMotionFsmFamily !== appState.motionFsmFamily ||
      (capabilityParameters("locomotion").fsm_speed_presets &&
       Number(control.fsm_id) !== appState.motionPresetFsm))
  ) {
    if (appState.motionEnabled) {
      disableMotionControl(manifestText("步态已变化，请重新启用运动控制", "Gait changed; enable motion control again"));
    }
    renderMotionPresetOptions(nextMotionFsmFamily);
    const preset = motionPresetValues(0, nextMotionFsmFamily);
    appState.motionPreset = {
      label: "低速",
      speedMode: 0,
      ...preset,
    };
    setText(
      "motionSpeedValue",
      `低速 · ${number(preset.forwardSpeed, nextMotionFsmFamily === "profile" ? 2 : 1)} m/s`,
    );
  }
  appState.motionPresetFsm = Number(control.fsm_id);
  appState.motionFsmFamily = nextMotionFsmFamily;
  const controlCapabilityAvailable =
    appState.robotManifest?.capabilities?.some((capability) =>
      ["locomotion", "joint_debug", "joint_teach"].includes(capability.key) &&
      capability.available === true) === true;
  const policyDisabled = Boolean(appState.robotManifest) &&
    !control.initialization_error && !controlCapabilityAvailable;
  const ready = control.initialized === true && control.enabled === true &&
    controlCapabilityAvailable;
  if (policyDisabled) appState.controlUnlocked = false;
  $("unlockControl").disabled = !ready;
  const badge = $("controlBadge");
  badge.classList.remove("locked", "unlocked", "error");
  if (policyDisabled) {
    badge.classList.add("locked");
    badge.textContent = "控制已禁用";
  } else if (!ready) {
    badge.classList.add("error");
    badge.textContent = "控制服务异常";
  } else if (appState.controlUnlocked) {
    badge.classList.add("unlocked");
    badge.textContent = "本页控制已解锁";
  } else {
    badge.classList.add("locked");
    badge.textContent = "控制已锁定";
  }
  setText(
    "topControlLock",
    ready ? (appState.controlUnlocked ? "已解锁" : "已锁定")
      : policyDisabled ? "控制已禁用" : "服务异常",
  );

  setText("controlFsmId", sportFresh ? integer(control.fsm_id) : "--");
  setText("topFsm", sportFresh ? integer(control.fsm_id) : "--");
  setText(
    "controlFsmName",
    sportFresh
      ? fsmDisplayName(control.fsm_id)
      : manifestText("运控状态未更新", "Motion state unavailable"),
  );
  setText(
    "controlFsmMode",
    sportFresh ? integer(control.fsm_mode) : "--",
  );
  setText(
    "controlFsmModeHint",
    !sportFresh ? manifestText("运控状态不可用，高层控制受限", "Motion state unavailable; high-level control is restricted")
      : Number(control.fsm_mode) === 0
      ? "静态 · 允许评估切换"
      : "动态 · 大部分切换禁止",
  );
  setText("controlTaskId", sportFresh ? integer(control.task_id) : "--");
  setText(
    "controlTaskTime",
    sportFresh
      ? `${number(control.task_time_s, 2)} s`
      : "--",
  );

  const command = control.last_command || {};
  const stateLabels = {
    idle: "空闲",
    queued: "等待执行",
    running: "正在执行",
    succeeded: "执行成功",
    failed: "执行失败",
  };
  const armRpcLabels = {
    queued: manifestText("等待派发 RPC", "Waiting to dispatch RPC"),
    running: manifestText("RPC 处理中；物理进度未知", "RPC in progress; physical progress unknown"),
    succeeded: manifestText("RPC 已返回；请查看动作状态", "RPC returned; check action state"),
    failed: manifestText("RPC 失败；请查看动作状态", "RPC failed; check action state"),
  };
  setText("controlLastState", appState.pcSession && command.category === "arm_action"
    ? armRpcLabels[command.state] || stateLabels[command.state]
    : stateLabels[command.state] || command.state || "空闲");
  const detail = command.request_id
    ? `#${integer(command.request_id)} · ${command.command || "--"}${
        command.action_name ? ` · ${command.action_name}` : ""
      }${
        command.state === "failed"
          ? ` · ${controlError(command.error)} · API ${integer(command.api_result)}`
          : ""
      }`
    : "尚未提交控制指令";
  setText("controlLastDetail", detail);
  setText("controlRaw", JSON.stringify(control, null, 2));
  renderArmPresetActions(control);
  renderTeachActions(control);
  renderMotionState(control.motion || {});
  document.querySelectorAll("[data-fsm-id]").forEach((button) => {
    button.classList.toggle(
      "active-fsm",
      sportFresh &&
        Number(button.dataset.fsmId) === Number(control.fsm_id),
    );
  });
  updateControlButtons();
}

function updateControlButtons() {
  const control = appState.controlData || {};
  const lastCommand = control.last_command || {};
  const commandState = lastCommand.state;
  const busy = commandState === "queued" || commandState === "running";
  const motionActive =
    control.motion?.active === true || currentMotionVector().active;
  const sportFresh =
    control.sport_state_received === true &&
    Number(control.sport_state_age_ms) <= 1000;
  const staticState = sportFresh && Number(control.fsm_mode) === 0;
  const armStatic =
    sportFresh &&
    (Number(control.fsm_mode) === 0 || Number(control.fsm_mode) === 3);
  const armFsm = isLocomotionFsm(control);
  const serviceReady =
    appState.controlUnlocked &&
    control.initialized === true &&
    control.enabled === true &&
    appState.socket?.readyState === WebSocket.OPEN;
  const baseReady = serviceReady && !busy;
  const armInterrupts =
    capabilityParameters("joint_debug").arm_action_interrupts === "true";
  const locomotionAvailable = capabilityAvailable("locomotion");

  document.querySelectorAll(".control-command").forEach((button) => {
    const category = button.dataset.category;
    const command = button.dataset.command;
    let allowed = baseReady;
    if (category === "mode") allowed = allowed && locomotionAvailable;
    if (command !== "damp" && command !== "stop_move") {
      allowed = allowed && !motionActive;
      allowed = category === "mode"
        ? allowed && sportFresh && modeTransitionAllowed(command, control)
        : allowed && staticState;
    }
    if (category === "arm_action") {
      const interrupt =
        armInterrupts &&
        ((command === "execute" && Number(button.dataset.argument) === 99) ||
         (command === "stop_custom" && lastCommand.category === "arm_action" &&
          lastCommand.command === "execute_custom"));
      allowed = interrupt
        ? serviceReady
        : baseReady && armStatic && armFsm;
    }
    if (command === "execute_custom") {
      allowed = allowed && Boolean($("teachActionSelect").value);
    }
    button.disabled = !allowed;
  });
  updateMotionControls();
}

function isLocomotionFsm(control = appState.controlData || {}) {
  const allowed = csvSet(capabilityParameters("locomotion").allowed_fsm);
  return allowed.has(String(Number(control.fsm_id)));
}

function isWalkRunFsm(control = appState.controlData || {}) {
  return [801, 802].includes(Number(control.fsm_id));
}

function motionFsmFamily(control = appState.controlData || {}) {
  if ([500, 501].includes(Number(control.fsm_id))) return "regular";
  if (isWalkRunFsm(control)) return "walkrun";
  if (isLocomotionFsm(control)) return "profile";
  return null;
}

function locomotionLimit(name, fallback) {
  const value = Number(capabilityParameters("locomotion")[name]);
  return Number.isFinite(value) && value > 0 ? value : fallback;
}

function motionPresetValues(speedMode, family = appState.motionFsmFamily) {
  if (family === "profile") {
    const configured = window.MotionPolicy.preset(
      capabilityParameters("locomotion"), appState.controlData?.fsm_id, speedMode);
    if (configured) return configured;
    return {
      forwardSpeed: locomotionLimit("forward_hard_limit_mps", 0.5),
      lateralSpeed: locomotionLimit("lateral_hard_limit_mps", 0.2),
      yawSpeed: locomotionLimit("yaw_hard_limit_radps", 0.5),
    };
  }
  if (speedMode === 3) {
    return { forwardSpeed: 3.0, lateralSpeed: 1.0, yawSpeed: 1.5 };
  }
  if (family === "walkrun") {
    return speedMode === 1
      ? { forwardSpeed: 1.0, lateralSpeed: 0.6, yawSpeed: 1.3 }
      : { forwardSpeed: 0.5, lateralSpeed: 0.4, yawSpeed: 1.1 };
  }
  return speedMode === 1
    ? { forwardSpeed: 1.0, lateralSpeed: 0.35, yawSpeed: 0.8 }
    : { forwardSpeed: 0.5, lateralSpeed: 0.2, yawSpeed: 0.5 };
}

function renderMotionPresetOptions(family) {
  const parameters = capabilityParameters("locomotion");
  const forwardDigits = family === "profile" ? 2 : 1;
  document.querySelectorAll(".motion-speed-button").forEach((button) => {
    const speedMode = Number(button.dataset.speedMode);
    const preset = motionPresetValues(speedMode, family);
    const label = window.MotionPolicy.label(parameters, speedMode, window.UiI18n?.language) ||
      manifestText(speedMode === 0 ? "低速" : speedMode === 1 ? "中速" : "高速",
                   speedMode === 0 ? "Low" : speedMode === 1 ? "Medium" : "High");
    button.querySelector("strong").textContent = label;
    button.dataset.forwardSpeed = String(preset.forwardSpeed);
    button.dataset.lateralSpeed = String(preset.lateralSpeed);
    button.dataset.yawSpeed = String(preset.yawSpeed);
    button.querySelector("span").textContent =
      manifestText(`前进 ${preset.forwardSpeed.toFixed(forwardDigits)} m/s · 横移 ${preset.lateralSpeed.toFixed(2)} m/s · 转向 ${preset.yawSpeed.toFixed(2)} rad/s`,
        `Forward ${preset.forwardSpeed.toFixed(forwardDigits)} m/s · Strafe ${preset.lateralSpeed.toFixed(2)} m/s · Turn ${preset.yawSpeed.toFixed(2)} rad/s`);
  });
}

function motionPresetAllowed() {
  const speedMode = appState.motionPreset.speedMode;
  if (!csvSet(capabilityParameters("locomotion").speed_modes)
    .has(String(speedMode))) return false;
  return !speedModeRequiresWalkRun(speedMode) || isWalkRunFsm();
}

function speedModeRequiresWalkRun(speedMode) {
  return Number(speedMode) === 3 &&
    !capabilityParameters("locomotion").speed_presets;
}

function motionBaseReady() {
  const control = appState.controlData || {};
  return (
    capabilityAvailable("locomotion") &&
    appState.controlUnlocked &&
    control.initialized === true &&
    control.enabled === true &&
    control.sport_state_received === true &&
    Number(control.sport_state_age_ms) <= 1000 &&
    isLocomotionFsm(control) &&
    appState.socket?.readyState === WebSocket.OPEN
  );
}

function updateMotionControls() {
  const baseReady = motionBaseReady();
  const presetReady = motionPresetAllowed();
  const ready = baseReady && presetReady && appState.motionEnabled;
  document.querySelectorAll(".motion-pad-button").forEach((button) => {
    button.disabled = !ready;
  });
  $("enableMotionControl").disabled =
    !baseReady || !presetReady || appState.motionEnabled;
  $("disableMotionControl").disabled = !appState.motionEnabled;
  document.querySelectorAll(".motion-speed-button").forEach((button) => {
    const requiresWalkRun = speedModeRequiresWalkRun(button.dataset.speedMode);
    button.disabled =
      !baseReady || (requiresWalkRun && !isWalkRunFsm());
    button.classList.toggle(
      "selected",
      Number(button.dataset.speedMode) ===
        appState.motionPreset.speedMode,
    );
  });

  const badge = $("motionControlBadge");
  badge.classList.remove("locked", "ready", "active", "error");
  if (!isLocomotionFsm()) {
    badge.classList.add("locked");
    const control = appState.controlData || {};
    badge.textContent = control.sport_state_received
      ? manifestText(
          `当前 ${fsmDisplayName(control.fsm_id)}（FSM ${integer(control.fsm_id)}），请先切换到可移动模式`,
          `Current state: ${fsmDisplayName(control.fsm_id)} (FSM ${integer(control.fsm_id)}). Switch to a movable mode first.`,
        )
      : manifestText("等待运控状态", "Waiting for motion-control state");
  } else if (!presetReady) {
    badge.classList.add("locked");
    badge.textContent = "当前档位需要走跑 FSM";
  } else if (!appState.motionEnabled) {
    badge.classList.add("locked");
    badge.textContent = "运动控制未启用";
  } else {
    const vector = currentMotionVector();
    badge.classList.add(vector.active ? "active" : "ready");
    badge.textContent = vector.active ? "正在响应按键" : "键盘控制已就绪";
  }
}

function renderMotionState(motion) {
  const stateLabels = {
    queued: "等待发送",
    running: "正在发送",
    active: "运动指令生效",
    stopped: "已停止",
    failed: "发送失败",
  };
  setText(
    "motionCommandState",
    stateLabels[motion.state] || motion.state || "已停止",
  );
  if (motion.state === "failed") {
    const feedback = $("motionFeedback");
    feedback.className = "error";
    feedback.textContent = `运动接口失败：${controlError(motion.error)}，API ${integer(
      motion.api_result,
    )}`;
    appState.motionEnabled = false;
    releaseAllMotionInput(false);
  }
  if (appState.motionEnabled && !isLocomotionFsm()) {
    disableMotionControl("FSM 已离开运控模式，运动控制已自动停止");
  } else if (appState.motionEnabled && !motionPresetAllowed()) {
    disableMotionControl("当前速度档位不适用于该 FSM，运动已自动停止");
  }
}

function openMotionEnableConfirmation() {
  if (
    !motionBaseReady() ||
    !motionPresetAllowed() ||
    appState.motionEnabled
  ) {
    return;
  }
  appState.pendingControl = {
    localAction: "enable_motion",
    label: "启用键盘连续运动",
  };
  setText("controlConfirmTitle", "确认启用：键盘运动控制");
  setText(
    "controlConfirmWarning",
    `当前选择${appState.motionPreset.label}（前进最高 ${number(
      appState.motionPreset.forwardSpeed,
      capabilityParameters("locomotion").speed_presets ? 2 : 1,
    )} m/s）。W/S 控制前后，A/D 控制转向，Q/E 控制横向平移；松开、窗口失焦或切换标签页会停止。`,
  );
  $("submitControlCommand").disabled = false;
  setText("controlDialogFeedback", "");
  $("controlConfirmDialog").showModal();
  $("submitControlCommand").focus();
}

function enableMotionControl() {
  appState.motionEnabled = true;
  const feedback = $("motionFeedback");
  feedback.className = "ok";
  feedback.textContent = "键盘运动已启用：按住移动，松开停止";
  updateMotionControls();
}

function disableMotionControl(reason = "键盘运动控制已停用") {
  appState.motionEnabled = false;
  releaseAllMotionInput(appState.motionInputOwned);
  const feedback = $("motionFeedback");
  feedback.className = "";
  feedback.textContent = reason;
  updateMotionControls();
}

function currentMotionKeys() {
  const keys = new Set(appState.keyboardMotionKeys);
  for (const key of appState.pointerMotionKeys.values()) {
    keys.add(key);
  }
  return keys;
}

function currentMotionVector() {
  const keys = currentMotionKeys();
  let forward = Number(keys.has("w")) - Number(keys.has("s"));
  let lateral = Number(keys.has("q")) - Number(keys.has("e"));
  const turn = Number(keys.has("a")) - Number(keys.has("d"));
  const active = forward !== 0 || lateral !== 0 || turn !== 0;
  if (forward !== 0 && lateral !== 0) {
    forward /= Math.SQRT2;
    lateral /= Math.SQRT2;
  }
  const preset = appState.motionPreset;
  return {
    active,
    vx: active ? forward * preset.forwardSpeed : 0,
    vy: active ? lateral * preset.lateralSpeed : 0,
    vyaw: active ? turn * preset.yawSpeed : 0,
    speedMode: preset.speedMode,
    keys,
  };
}

function motionDirectionLabel(vector) {
  const labels = [];
  if (vector.vx > 0) labels.push("向前");
  if (vector.vx < 0) labels.push("向后");
  if (vector.vy > 0) labels.push("向左");
  if (vector.vy < 0) labels.push("向右");
  if (vector.vyaw > 0) labels.push("左转");
  if (vector.vyaw < 0) labels.push("右转");
  return labels.join(" + ") || "--";
}

function renderMotionVector(vector) {
  setText("motionDirection", motionDirectionLabel(vector));
  setText(
    "motionVelocity",
    `前后 ${number(vector.vx, 2)} m/s · 横移 ${number(
      vector.vy,
      2,
    )} m/s · 转向 ${number(vector.vyaw, 2)} rad/s`,
  );
  document.querySelectorAll(".motion-pad-button").forEach((button) => {
    button.classList.toggle(
      "pressed",
      vector.keys.has(button.dataset.motionKey),
    );
  });
  updateMotionControls();
}

async function flushMotionRequests() {
  if (appState.motionRequestInFlight) return;
  appState.motionRequestInFlight = true;
  while (appState.pendingMotionRequest) {
    const request = appState.pendingMotionRequest;
    appState.pendingMotionRequest = null;
    try {
      const response = await fetch("/api/control/velocity", {
        method: "POST",
        headers: sessionHeaders({ "Content-Type": "application/json" }),
        body: JSON.stringify(request),
        keepalive: request.active === false,
      });
      const result = await response.json();
      if (!response.ok || !result.accepted) {
        throw new Error(result.error || `HTTP ${response.status}`);
      }
      if (!request.active && !appState.pendingMotionRequest?.active) {
        appState.motionInputOwned = false;
      }
    } catch (error) {
      const feedback = $("motionFeedback");
      feedback.className = "error";
      feedback.textContent = `运动请求失败：${controlError(error.message)}`;
      appState.motionEnabled = false;
      stopMotionKeepalive();
      appState.keyboardMotionKeys.clear();
      appState.pointerMotionKeys.clear();
      renderMotionVector(currentMotionVector());
      break;
    }
  }
  appState.motionRequestInFlight = false;
}

function queueMotionRequest(vector) {
  if (vector.active) appState.motionInputOwned = true;
  appState.pendingMotionRequest = {
    vx: vector.active ? vector.vx : 0,
    vy: vector.active ? vector.vy : 0,
    vyaw: vector.active ? vector.vyaw : 0,
    speed_mode: vector.active ? vector.speedMode : 0,
    active: vector.active,
  };
  flushMotionRequests();
}

function stopMotionKeepalive() {
  if (!appState.motionKeepaliveTimer) return;
  clearInterval(appState.motionKeepaliveTimer);
  appState.motionKeepaliveTimer = null;
}

function motionKeepaliveIntervalMs() {
  const leaseSeconds = Number(
    capabilityParameters("locomotion").velocity_lease_seconds,
  );
  return Number.isFinite(leaseSeconds) && leaseSeconds > 0
    ? Math.max(100, Math.floor(leaseSeconds * 500))
    : 100;
}

function syncMotionKeepalive(vector = currentMotionVector()) {
  const shouldRun =
    appState.motionEnabled &&
    vector.active &&
    motionBaseReady() &&
    !document.hidden;
  if (!shouldRun) {
    stopMotionKeepalive();
    return;
  }
  if (appState.motionKeepaliveTimer) return;
  appState.motionKeepaliveTimer = setInterval(() => {
    const current = currentMotionVector();
    if (
      !appState.motionEnabled ||
      !current.active ||
      !motionBaseReady() ||
      document.hidden
    ) {
      stopMotionKeepalive();
      return;
    }
    queueMotionRequest(current);
  }, motionKeepaliveIntervalMs());
}

function applyMotionInput() {
  const vector = currentMotionVector();
  renderMotionVector(vector);
  if (!appState.motionEnabled || !motionBaseReady()) {
    if (vector.active) releaseAllMotionInput(true);
    return;
  }
  queueMotionRequest(vector);
  syncMotionKeepalive(vector);
}

function releaseAllMotionInput(sendStop = true) {
  stopMotionKeepalive();
  appState.keyboardMotionKeys.clear();
  appState.pointerMotionKeys.clear();
  const stopped = currentMotionVector();
  renderMotionVector(stopped);
  if (sendStop) queueMotionRequest(stopped);
}

function emergencyStopMotion(reason = "已发送立即停止") {
  releaseAllMotionInput(true);
  const feedback = $("motionFeedback");
  feedback.className = "ok";
  feedback.textContent = reason;
}

function selectMotionPreset(button) {
  if (button.disabled) return;
  if (currentMotionVector().active) {
    emergencyStopMotion("切换速度档位，已先停止当前运动");
  }
  appState.motionPreset = {
    label: button.querySelector("strong").textContent,
    speedMode: Number(button.dataset.speedMode),
    forwardSpeed: Number(button.dataset.forwardSpeed),
    lateralSpeed: Number(button.dataset.lateralSpeed),
    yawSpeed: Number(button.dataset.yawSpeed),
  };
  setText(
    "motionSpeedValue",
    `${appState.motionPreset.label} · ${number(
      appState.motionPreset.forwardSpeed,
      capabilityParameters("locomotion").speed_presets ? 2 : 1,
    )} m/s`,
  );
  const feedback = $("motionFeedback");
  feedback.className =
    appState.motionPreset.speedMode === 3 ? "error" : "ok";
  feedback.textContent =
    appState.motionPreset.speedMode === 3
      ? "已选择高速；仅可在空旷场地使用"
      : `已选择${appState.motionPreset.label}`;
  renderMotionVector(currentMotionVector());
}

function unlockControl() {
  const hint = $("controlLockHint");
  appState.controlUnlocked = true;
  hint.className = "ok";
  hint.textContent = "本页控制已解锁；每条指令仍需点击一次弹窗确认";
  renderControl(appState.controlData || {});
}

function lockControl() {
  if (appState.motionEnabled) {
    disableMotionControl("本页控制已锁定，运动已停止");
  }
  appState.controlUnlocked = false;
  appState.pendingControl = null;
  const hint = $("controlLockHint");
  hint.className = "";
  hint.textContent = "本页控制已锁定；这只是防误触，不是访问认证";
  if ($("controlConfirmDialog").open) $("controlConfirmDialog").close();
  renderControl(appState.controlData || {});
}

function openControlConfirmation(button) {
  if (button.disabled || !appState.controlUnlocked) return;
  const command = button.dataset.command;
  const actionName =
    command === "execute_custom" ? $("teachActionSelect").value : "";
  if (command === "execute_custom" && !actionName) return;
  const label =
    command === "execute_custom"
      ? `示教动作 ${actionName}`
      : button.dataset.label;
  appState.pendingControl = {
    category: button.dataset.category,
    command,
    argument: Number(button.dataset.argument || 0),
    actionName,
    label,
  };
  setText("controlConfirmTitle", `确认执行：${appState.pendingControl.label}`);
  const targetFsm = Number(button.dataset.fsmId);
  const noBalanceFsm = [0, 1, 2, 3, 4, 1001, 1002, 1004, 1007, 2006].includes(targetFsm);
  const highDynamic =
    button.dataset.highDynamic === "true" ||
    csvSet(capabilityParameters("locomotion").dangerous_commands).has(command);
  setText(
    "controlConfirmWarning",
    command === "execute_custom"
      ? `即将播放固件中已录制的示教动作“${actionName}”。该动作可能包含较大幅度或不可预期的上肢运动，请确认机器人可靠支撑且周围无人。`
      : highDynamic
        ? manifestText(
            "该动作属于高动态或高负载动作，可能造成跳跃、翻转、快速位移或电机升温。仅可在空旷、防滑且无人区域执行，并确保随时可以安全急停。",
            "This is a high-dynamic or high-load action that may jump, flip, move quickly, or heat the motors. Use it only in a clear, non-slip area with no people nearby and keep a safe emergency-stop path available.",
          )
      : noBalanceFsm
        ? "该模式没有平衡控制，机器人可能立即失去支撑。确认机器人已经可靠固定。"
        : "该动作可能造成机器人移动、倒地或与周围物体碰撞。确认安全空间充足。",
  );
  $("submitControlCommand").disabled = false;
  setText("controlDialogFeedback", "");
  $("controlConfirmDialog").showModal();
  $("submitControlCommand").focus();
}

function createRequestKey() {
  if (globalThis.crypto?.randomUUID) {
    return crypto.randomUUID();
  }
  return `request-${Date.now()}-${Math.random().toString(36).slice(2, 12)}`;
}

async function submitControl(event) {
  event.preventDefault();
  const pending = appState.pendingControl;
  if (!pending || !appState.controlUnlocked) return;

  const submit = $("submitControlCommand");
  submit.disabled = true;
  if (pending.localAction === "enable_motion") {
    enableMotionControl();
    $("controlConfirmDialog").close();
    appState.pendingControl = null;
    return;
  }
  setText("controlDialogFeedback", "正在提交一次性控制指令…");
  try {
    const response = await fetch("/api/control/command", {
      method: "POST",
      headers: sessionHeaders({ "Content-Type": "application/json" }),
      body: JSON.stringify({
        request_key: createRequestKey(),
        category: pending.category,
        command: pending.command,
        argument: pending.argument,
        action_name: pending.actionName || "",
        confirmed: true,
      }),
    });
    const result = await response.json();
    if (!response.ok || !result.accepted) {
      throw new Error(result.error || `HTTP ${response.status}`);
    }
    $("controlConfirmDialog").close();
    const hint = $("controlLockHint");
    hint.className = "ok";
    hint.textContent = `控制请求 #${result.request_id} 已接受，等待机器人状态确认`;
    appState.pendingControl = null;
  } catch (error) {
    setText("controlDialogFeedback", `提交失败：${controlError(error.message)}`);
    submit.disabled = false;
  }
}

function renderSources(sources) {
  const strip = $("sourceStrip");
  strip.replaceChildren();
  for (const [key, label] of Object.entries(sourceLabels)) {
    if (!telemetrySourceDeclared(key)) continue;
    const source = sources[key] || { status: "offline", age_ms: null };
    const item = document.createElement("div");
    item.className = "source-item";

    const name = document.createElement("span");
    name.textContent = label;

    const state = document.createElement("span");
    state.className = `state-chip ${source.status || "offline"}`;
    const age =
      source.age_ms === null || source.age_ms === undefined
        ? ""
        : ` · ${integer(source.age_ms)}ms`;
    state.textContent = `${statusLabels[source.status] || "未知"}${age}`;

    item.append(name, state);
    strip.append(item);
  }
}

function hex32(value) {
  if (value === null || value === undefined || !Number.isFinite(Number(value))) {
    return "--";
  }
  return `0x${(Number(value) >>> 0).toString(16).toUpperCase().padStart(8, "0")}`;
}

function decodeMotorState(value) {
  const raw = Number(value) >>> 0;
  if (raw === 0) return [];
  const encoding = capabilityParameters("telemetry").motor_fault_encoding;
  if (encoding === "go2_reserve0") {
    return decodeFaultBits(raw, go2MotorFaults);
  }
  if (encoding !== "hg_motorstate") {
    return ["电机错误标志 raw " + hex32(raw)];
  }

  return decodeFaultBits(raw, motorStateFaults);
}

function decodeFaultBits(rawValue, definitions) {
  const raw = Number(rawValue) >>> 0;
  let knownMask = 0;
  const labels = [];
  definitions.forEach(([mask, label]) => {
    knownMask = (knownMask | mask) >>> 0;
    if ((raw & mask) !== 0) labels.push(label);
  });
  const unknown = (raw & ~knownMask) >>> 0;
  if (unknown !== 0) labels.push(`未知位 ${hex32(unknown)}`);
  return labels;
}

function decodeGo2Fault(sourceValue, codeValue) {
  const source = Number(sourceValue) >>> 0;
  const code = Number(codeValue) >>> 0;
  if (source >= 300 && source < 320) {
    return { source: `电机 ${source - 300}`, labels: decodeFaultBits(code, go2MotorFaults) };
  }
  const definition = go2FaultSources[source];
  return definition
    ? { source: definition[0], labels: decodeFaultBits(code, definition[1]) }
    : { source: `未公开故障源 ${source}`, labels: [`raw ${hex32(code)}`] };
}

function renderGo2FaultService(data, issues) {
  const service = data.fault_service || {};
  const entries = Array.isArray(service.entries) ? service.entries : [];
  const list = $("diagnosticFaultServiceList");
  list.replaceChildren();
  setText("diagnosticFaultServiceStatus", service.received ? "已接收" : "未收到数据");
  setText("diagnosticFaultServiceCount", service.received && service.parse_valid ? String(entries.length) : "--");
  setText("diagnosticFaultServiceAge", service.age_ms === null || service.age_ms === undefined ? "--" : `${integer(service.age_ms)} ms`);
  setText("diagnosticFaultServiceParse", service.received ? (service.parse_valid ? "格式正常" : `解析失败：${service.parse_error || "unknown"}`) : "--");
  setText("faultServiceRaw", service.raw_json || "--");

  if (!service.received) {
    const item = document.createElement("div");
    item.className = "diagnostic-fault";
    item.textContent = "等待 rt/errorlist；直接 LowState 故障检查仍然有效。";
    list.append(item);
    return;
  }
  if (!service.parse_valid) {
    issues.push({ level: "warning", text: `故障集合格式异常：${service.parse_error || "unknown"}` });
    return;
  }
  if (entries.length === 0) {
    const item = document.createElement("div");
    item.className = "diagnostic-fault ok";
    item.textContent = "故障集合当前为空";
    list.append(item);
    return;
  }
  entries.forEach((entry) => {
    const decoded = decodeGo2Fault(entry.source, entry.code);
    const item = document.createElement("div");
    item.className = "diagnostic-fault error";
    const title = document.createElement("strong");
    title.textContent = `${decoded.source} · ${hex32(entry.code)}`;
    const detail = document.createElement("span");
    detail.textContent = decoded.labels.join(" / ");
    item.append(title, detail);
    list.append(item);
    const source = Number(entry.source) >>> 0;
    if (source === 200 || source === 400 || source === 500 ||
        (source !== 100 && (source < 300 || source >= 320))) {
      issues.push({ level: "error", text: `${decoded.source}：${decoded.labels.join(" / ")}` });
    }
  });
}

function maxMotorTemperature(joints, index) {
  let result = null;
  joints.forEach((joint) => {
    const value = Number(joint?.temperature_raw?.[index]);
    if (!Number.isFinite(value)) return;
    if (!result || value > result.value) {
      result = { value, name: joint.name || `motor ${integer(joint.index)}` };
    }
  });
  return result;
}

function renderBatteryDiagnostics(card, battery, batteryFresh, batterySohSupported) {
  const setText = (id, value) => { card.querySelector(`[data-diagnostic-field="${id}"]`).textContent = value; };
  const batteryCells = Array.isArray(battery.cell_voltage_raw)
    ? battery.cell_voltage_raw.map(Number).filter((value) => Number.isFinite(value) && value > 0)
    : [];
  const batteryTemps = Array.isArray(battery.temperature_raw)
    ? battery.temperature_raw.map(Number).filter(Number.isFinite)
    : [];
  setText(
    "diagnosticBatteryHealth",
    batteryFresh
      ? String(integer(battery.soc_pct)) +
        "% / " +
        (batterySohSupported ? String(integer(battery.soh_pct)) + "%" : "--")
      : "--",
  );
  setText(
    "diagnosticBatteryCellRange",
    batteryCells.length
      ? `${integer(Math.min(...batteryCells))}–${integer(Math.max(...batteryCells))}`
      : "--",
  );
  setText(
    "diagnosticBatteryCellDelta",
    batteryCells.length
      ? integer(Math.max(...batteryCells) - Math.min(...batteryCells))
      : "--",
  );
  setText("diagnosticBatteryCurrent", integer(battery.current_raw));
  setText(
    "diagnosticBatteryTemp",
    batteryTemps.length ? integer(Math.max(...batteryTemps)) : "--",
  );
  setText(
    "diagnosticBatteryState",
    Array.isArray(battery.state_raw)
      ? battery.state_raw.map(hex32).join(" / ")
      : "--",
  );

}

function renderDiagnostics(data) {
  const sources = data.sources || {};
  const motorFresh = telemetrySourceFresh(sources, "low_state");
  const joints = motorFresh && Array.isArray(data.joints) ? data.joints : [];
  const reserved = motorFresh && Array.isArray(data.reserved_motor_slots)
    ? data.reserved_motor_slots
    : [];
  const mainboardFresh = telemetrySourceFresh(sources, "mainboard");
  const odometryFresh = telemetrySourceFresh(sources, "odometry");
  const mainboard = mainboardFresh ? data.mainboard || {} : {};
  const odometry = odometryFresh ? data.odometry || {} : {};
  const control = data.control || {};
  const voice = data.voice || {};
  const telemetryParameters = capabilityParameters("telemetry");
  const motorFaultEncoding = telemetryParameters.motor_fault_encoding || "raw";
  const motorTemperatureChannels = Number(
    telemetryParameters.motor_temperature_channels || 1,
  );
  const batterySohSupported =
    telemetryParameters.battery_soh_supported !== "false";

  const sourceEntries = Object.entries(sourceLabels)
    .filter(([key]) => telemetrySourceDeclared(key))
    .map(([key, label]) => [
      key,
      label,
      sources[key] || { status: "offline", age_ms: null },
    ]);
  const onlineCount = sourceEntries.filter(([, , source]) => source.status === "online").length;
  const offlineSources = sourceEntries.filter(([, , source]) => source.status === "offline");
  const delayedSources = sourceEntries.filter(([, , source]) => source.status === "delayed");
  const lowState = sources.low_state || {};

  setText("diagnosticDdsState", data.dds_initialized ? "已初始化" : "初始化失败");
  setText("diagnosticSourceHealth", `${onlineCount}/${sourceEntries.length} 在线`);
  setText(
    "diagnosticLowStateAge",
    lowState.age_ms === null || lowState.age_ms === undefined
      ? "--"
      : `${integer(lowState.age_ms)} ms · ${statusLabels[lowState.status] || "未知"}`,
  );
  const odometryCodeIsMotionState =
    telemetryParameters.odometry_error_code_role === "motion_state_id";
  setText("diagnosticOdomLabel", odometryCodeIsMotionState ? "运动状态机 raw" : "里程计 error_code");
  setText("diagnosticOdomError", odometryCodeIsMotionState ? integer(odometry.error_code) : hex32(odometry.error_code));
  const componentState = motorFresh ? Number(data.robot?.low_state_component_state_raw) >>> 0 : 0;
  setText(
    "diagnosticComponentState",
    motorFresh && motorFaultEncoding === "go2_reserve0"
      ? `${hex32(componentState)} · ${decodeFaultBits(componentState, go2ComponentStateBits).join(" / ") || "正常"}`
      : "--",
  );

  const bodyFaults = joints.filter((joint) => (Number(joint.state_raw) >>> 0) !== 0);
  const reservedFaults = reserved.filter((motor) => (Number(motor.state_raw) >>> 0) !== 0);
  setText("diagnosticMotorFaultCount", motorFresh ? String(bodyFaults.length) : "--");

  const shellTemp = maxMotorTemperature(joints, 0);
  const windingTemp =
    motorTemperatureChannels > 1 ? maxMotorTemperature(joints, 1) : null;
  setText(
    "diagnosticMotorShellTemp",
    shellTemp ? `${integer(shellTemp.value)} · ${shellTemp.name}` : "--",
  );
  setText(
    "diagnosticMotorWindingTemp",
    windingTemp ? `${integer(windingTemp.value)} · ${windingTemp.name}` : "--",
  );

  const motorVoltages = joints
    .map((joint) => Number(joint.voltage_v))
    .filter((value) => Number.isFinite(value) && value > 0);
  setText(
    "diagnosticMotorVoltage",
    motorVoltages.length
      ? `${number(Math.min(...motorVoltages), 2)}–${number(Math.max(...motorVoltages), 2)} V`
      : "--",
  );

  const faultList = $("diagnosticMotorFaultList");
  faultList.replaceChildren();
  const allMotorFaults = [...bodyFaults, ...reservedFaults];
  if (allMotorFaults.length === 0) {
    const ok = document.createElement("div");
    ok.className = `diagnostic-fault ${motorFresh ? "ok" : ""}`;
    ok.textContent = motorFresh ? "当前未发现电机已公开故障位" : manifestText("等待新鲜 LowState，无法判定电机状态", "Waiting for fresh LowState; motor status is unknown");
    faultList.append(ok);
  } else {
    allMotorFaults.forEach((motor) => {
      const item = document.createElement("div");
      item.className = "diagnostic-fault error";
      const title = document.createElement("strong");
      title.textContent = `${motor.name || `motor ${integer(motor.index)}`} · ${hex32(motor.state_raw)}`;
      const detail = document.createElement("span");
      const labels = decodeMotorState(motor.state_raw);
      detail.textContent = labels.length ? labels.join(" / ") : "未知电机状态";
      item.append(title, detail);
      faultList.append(item);
    });
  }

  const reservedHint = $("diagnosticReservedMotorHint");
  const hasReservedTimeout =
    motorFaultEncoding === "hg_motorstate" &&
    reservedFaults.some((motor) => {
      const raw = Number(motor.state_raw) >>> 0;
      return (raw & 0x40000000) !== 0 || (raw & 0x80000000) !== 0;
    });
  reservedHint.hidden = !hasReservedTimeout;
  reservedHint.textContent = hasReservedTimeout
    ? "保留/扩展槽出现 PC/电机断联超时；若对应电机未安装，请核对外设配置。"
    : "";

  renderDiagnosticBatteries(data, batterySohSupported);

  const mainboardTemps = Array.isArray(mainboard.temperature_raw)
    ? mainboard.temperature_raw.map(Number).filter(Number.isFinite)
    : [];
  setText(
    "diagnosticMainboardTemp",
    mainboardTemps.length ? integer(Math.max(...mainboardTemps)) : "--",
  );
  setText(
    "diagnosticMainboardFan",
    Array.isArray(mainboard.fan_state_raw)
      ? mainboard.fan_state_raw.map(integer).join(" / ")
      : "--",
  );
  setText(
    "diagnosticMainboardValue",
    Array.isArray(mainboard.value_raw)
      ? mainboard.value_raw.map((value) => number(value, 3)).join(" / ")
      : "--",
  );
  setText(
    "diagnosticMainboardState",
    Array.isArray(mainboard.state_raw)
      ? mainboard.state_raw.map(hex32).join(" / ")
      : "--",
  );

  const issues = [];
  for (const pack of data.batteries || []) {
    if (pack.state?.status === "online" &&
        !(pack.cell_voltage_raw || []).some((value) => Number(value) > 0)) {
      issues.push({level: "warning", text: manifestText(
        `电池 ${pack.id}：BMS 已收帧，但没有有效电芯电压；请核对电池安装与 BMS 数据。`,
        `Battery ${pack.id}: BMS frames received without valid cell voltages; check battery installation and BMS data.`)});
    }
  }
  if (telemetryParameters.fault_service_topic) {
    renderGo2FaultService(data, issues);
  }
  if (!data.dds_initialized) {
    issues.push({ level: "error", text: `DDS 初始化失败：${data.dds_error || "请检查网卡与 SDK2 环境"}` });
  }
  if (offlineSources.length) {
    issues.push({
      level: offlineSources.some(([key]) => csvSet(telemetryParameters.required_sources || "low_state").has(key)) ? "error" : "warning",
      text: `数据源离线：${offlineSources.map(([, label]) => label).join(" / ")}`,
    });
  }
  if (delayedSources.length) {
    issues.push({
      level: "warning",
      text: `数据源延迟：${delayedSources.map(([, label]) => label).join(" / ")}`,
    });
  }
  if (bodyFaults.length) {
    const warningOnly = bodyFaults.every(
      (motor) => ((Number(motor.state_raw) >>> 0) & ~0x00020000) === 0,
    );
    issues.push({
      level: warningOnly ? "warning" : "error",
      text: `机身电机有 ${bodyFaults.length} 个 state_raw 非零`,
    });
  }
  if (reservedFaults.length) {
    const reservedSlots = reservedFaults
      .map((motor) => integer(motor.index))
      .join(", ");
    issues.push({
      level: "warning",
      text: `保留/扩展槽 ${reservedSlots} 有 ${reservedFaults.length} 个 state_raw 非零`,
    });
  }
  const componentFault = componentState & 0xD2;
  if (componentFault !== 0 && motorFaultEncoding === "go2_reserve0") {
    issues.push({
      level: "error",
      text: `底层组件异常：${decodeFaultBits(componentFault, go2ComponentStateBits).join(" / ")}`,
    });
  }
  if (!odometryCodeIsMotionState && (Number(odometry.error_code) >>> 0) !== 0) {
    issues.push({
      level: "warning",
      text: `里程计 error_code 非零：${hex32(odometry.error_code)}`,
    });
  }
  if (control.initialization_error) {
    issues.push({ level: "error", text: `控制服务初始化异常：${control.initialization_error}` });
  }
  if (voice.initialization_error) {
    issues.push({ level: "warning", text: `语音服务初始化异常：${voice.initialization_error}` });
  }

  const issueList = $("diagnosticIssueList");
  issueList.replaceChildren();
  if (issues.length === 0) {
    const item = document.createElement("div");
    item.className = "diagnostic-issue ok";
    item.textContent = "当前可判定项未见异常";
    issueList.append(item);
  } else {
    issues.forEach((issue) => {
      const item = document.createElement("div");
      item.className = `diagnostic-issue ${issue.level}`;
      item.textContent = issue.text;
      issueList.append(item);
    });
  }

  const badge = $("diagnosticOverallBadge");
  const hasError = issues.some((issue) => issue.level === "error");
  badge.className = `state-chip ${hasError ? "offline" : issues.length ? "delayed" : "online"}`;
  badge.textContent = issues.length ? `${issues.length} 项需要检查` : "未发现已知故障";
  setText(
    "diagnosticOverallSummary",
    issues.length
      ? "以下项目来自当前实时遥测，请优先处理红色故障，再检查黄色告警。"
      : "DDS 数据源、电机已公开故障位、里程计及服务初始化状态当前未见异常。",
  );
}

function renderOdometry(odometry, source) {
  const fresh = source && source.status === "online";
  renderAxes("positionAxes", fresh ? odometry.position_m : null);
  renderAxes("velocityAxes", fresh ? odometry.velocity_m_s : null);
  setText("bodyHeight", fresh ? `${number(odometry.body_height_m)} m` : "--");
  setText("yawSpeed", fresh ? `${number(odometry.yaw_speed_rad_s)} rad/s` : "--");
  setText("odomMode", fresh ? integer(odometry.mode_raw) : "--");
  const error = fresh ? Number(odometry.error_code) : Number.NaN;
  setText(
    "odomError",
    Number.isFinite(error) ? `0x${error.toString(16).toUpperCase()}` : "--",
  );
}

function renderAxes(containerId, values) {
  const container = $(containerId);
  const labels = ["X", "Y", "Z"];
  container.replaceChildren();
  labels.forEach((label, index) => {
    const item = document.createElement("div");
    item.className = "axis-value";
    const axis = document.createElement("span");
    axis.textContent = label;
    const value = document.createElement("strong");
    value.textContent = number(values?.[index]);
    item.append(axis, value);
    container.append(item);
  });
}

function renderJoints(joints) {
  const tbody = $("jointTableBody");
  const seen = new Set();

  joints.forEach((joint) => {
    const index = Number(joint.index);
    seen.add(index);
    let record = appState.jointRows.get(index);
    if (!record) {
      const row = document.createElement("tr");
      row.tabIndex = 0;
      row.setAttribute("role", "button");
      const cells = Array.from({ length: 9 }, () =>
        document.createElement("td"),
      );
      cells.forEach((cell) => row.append(cell));
      cells[1].className = "joint-name";
      const zh = document.createElement("strong");
      const en = document.createElement("small");
      const state = document.createElement("span");
      cells[1].append(zh, en);
      cells[8].append(state);
      tbody.append(row);
      record = { row, cells, zh, en, state, joint: null };
      appState.jointRows.set(index, record);
    }

    record.joint = joint;
    record.row.dataset.jointName = joint.name || "";
    record.row.dataset.search =
      `${joint.index} ${joint.name || ""} ${joint.name_zh || ""}`.toLowerCase();
    record.row.dataset.state = Number(joint.state_raw) === 0 ? "zero" : "nonzero";

    const cells = record.cells;
    cells[0].textContent = String(joint.index);
    record.zh.textContent = joint.name_zh || "--";
    record.en.textContent = joint.name || "--";
    cells[2].textContent = integer(joint.mode_raw);
    cells[3].textContent = number(joint.q_rad);
    cells[4].textContent = number(joint.dq_rad_s);
    cells[5].textContent = number(joint.tau_est_nm);
    cells[6].textContent = arrayText(joint.temperature_raw, 0);
    cells[7].textContent = number(joint.voltage_v, 2);
    const isZero = Number(joint.state_raw) === 0;
    record.state.className = `state-chip ${isZero ? "zero" : "nonzero"}`;
    record.state.textContent = integer(joint.state_raw);
  });

  for (const [index, record] of appState.jointRows) {
    if (!seen.has(index)) {
      record.row.remove();
      appState.jointRows.delete(index);
    }
  }
  applyJointFilter();
}

function applyJointFilter() {
  const query = $("jointSearch").value.trim().toLowerCase();
  const filter = $("jointFilter").value;
  let visible = 0;
  for (const record of appState.jointRows.values()) {
    const matchesSearch = !query || record.row.dataset.search.includes(query);
    const matchesState =
      filter === "all" || record.row.dataset.state === filter;
    const show = matchesSearch && matchesState;
    record.row.hidden = !show;
    if (show) visible += 1;
  }
  $("emptyJoints").hidden = visible !== 0;
}

$("jointSearch").addEventListener("input", applyJointFilter);
$("jointFilter").addEventListener("change", applyJointFilter);
$("jointTableBody").addEventListener("keydown", (event) => {
  if ((event.key === "Enter" || event.key === " ") && event.target.matches("tr")) {
    event.preventDefault();
    event.target.click();
  }
});
$("ttsText").addEventListener("input", () => {
  setText("ttsCharCount", `${$("ttsText").value.length} / 240`);
  updateTtsButton();
});
$("ttsBackend").addEventListener("change", updateTtsBackendState);
updateTtsBackendState();
$("ttsForm").addEventListener("submit", submitTts);
$("enableAsr").addEventListener("click", () => setAsrEnabled(true));
$("disableAsr").addEventListener("click", () => setAsrEnabled(false));
$("llmModeSelect").addEventListener("change", handleLlmModeChange);
["customerLlmApiUrl", "customerLlmProxyUrl", "customerLlmModel"].forEach((id) => {
  $(id).addEventListener("input", markLlmConfigDirty);
});
$("customerLlmApiKey").addEventListener("focus", () => {
  if ($("customerLlmApiKey").dataset.savedKeyMask === "true") {
    $("customerLlmApiKey").select();
  }
});
$("customerLlmApiKey").addEventListener("input", () => {
  if ($("customerLlmApiKey").value !== SAVED_API_KEY_MASK) {
    $("customerLlmApiKey").dataset.savedKeyMask = "false";
  }
  markLlmConfigDirty();
});
["customerRolePrompt", "customerWakeWord", "customerQaPairs"].forEach((id) => {
  $(id).addEventListener("input", markCustomerVoiceConfigDirty);
});
$("customerWakeEnabled").addEventListener("change", markCustomerVoiceConfigDirty);
$("customerTtsBackend").addEventListener("change", markCustomerVoiceConfigDirty);
$("saveCustomerVoiceConfig").addEventListener("click", saveCustomerVoiceConfig);
$("openCustomerConfigFile").addEventListener("click", openCustomerConfigFile);
$("reloadCustomerConfigFile").addEventListener("click", () => reloadCustomerConfigFile(false));
$("saveCustomerConfigFile").addEventListener("click", saveCustomerConfigFile);
$("closeCustomerConfigFile").addEventListener("click", () => $("customerConfigFileDialog").close());
$("llmChatForm").addEventListener("submit", submitLlmChat);
document.querySelectorAll("[data-voice-tab]").forEach((button) => {
  button.addEventListener("click", () => setVoiceTab(button.dataset.voiceTab));
  button.addEventListener("keydown", (event) => {
    if (!['ArrowLeft', 'ArrowRight'].includes(event.key)) return;
    event.preventDefault();
    const tabs = ["llm", "asr", "tts"];
    const direction = event.key === 'ArrowRight' ? 1 : -1;
    const index = tabs.indexOf(appState.voiceTab);
    setVoiceTab(tabs[(index + direction + tabs.length) % tabs.length], true);
  });
});
document.querySelectorAll("[data-control-tab]").forEach((button) => {
  button.addEventListener("click", () => setControlTab(button.dataset.controlTab));
  button.addEventListener("keydown", (event) => {
    if (!["ArrowLeft", "ArrowRight"].includes(event.key)) return;
    event.preventDefault();
    const tabs = ["mode", "motion", "arm"];
    const direction = event.key === "ArrowRight" ? 1 : -1;
    const index = tabs.indexOf(appState.controlTab);
    setControlTab(tabs[(index + direction + tabs.length) % tabs.length], true);
  });
});
document.querySelectorAll("[data-llm-source]").forEach((button) => {
  button.addEventListener("click", () => setLlmInputMode(button.dataset.llmSource, true));
});
$("llmMessage").addEventListener("input", () => updateLlmComposerState());
$("llmMessage").addEventListener("keydown", (event) => {
  if (event.key !== "Enter" || event.shiftKey || event.isComposing) return;
  event.preventDefault();
  $("llmChatForm").requestSubmit();
});
$("useLatestAsr").addEventListener("click", () => setLlmInputMode("asr"));
$("sendLatestAsrToLlm").addEventListener("click", () => {
  setVoiceTab("llm");
  setLlmInputMode("asr");
  $("sendLlmMessage").focus();
});
$("clearLlmMessage").addEventListener("click", () => {
  $("llmMessage").value = "";
  updateLlmComposerState();
  setLlmInputMode("text", true);
});
$("copyLlmResponse").addEventListener("click", copyLlmResponse);
$("speakLlmResponseNow").addEventListener("click", speakCurrentLlmResponse);
setVoiceTab("llm");
setControlTab("mode");
setLlmInputMode("text");
function setVolumeFromPointer(event) {
  const slider = $("volumeSlider");
  const rect = slider.getBoundingClientRect();
  if (!rect.width) return;
  const ratio = Math.max(0, Math.min(1, (event.clientX - rect.left) / rect.width));
  const min = Number(slider.min) || 0;
  const max = Number(slider.max) || 100;
  const step = Number(slider.step) || 1;
  const value = Math.round((min + ratio * (max - min)) / step) * step;
  slider.value = String(Math.max(min, Math.min(max, value)));
  setText("volumeValue", `${slider.value}%`);
}
$("volumeSlider").addEventListener("pointerdown", (event) => {
  event.preventDefault();
  appState.volumeDraft = true;
  appState.volumePointerId = event.pointerId;
  $("volumeSlider").setPointerCapture?.(event.pointerId);
  setVolumeFromPointer(event);
});
$("volumeSlider").addEventListener("pointermove", (event) => {
  if (!appState.volumeDraft || appState.volumePointerId !== event.pointerId) return;
  setVolumeFromPointer(event);
});
$("volumeSlider").addEventListener("pointerup", (event) => {
  if (appState.volumePointerId !== event.pointerId) return;
  setVolumeFromPointer(event);
  $("volumeSlider").releasePointerCapture?.(event.pointerId);
  appState.volumePointerId = null;
  applyVolume();
});
$("volumeSlider").addEventListener("input", () => {
  appState.volumeDraft = true;
  setText("volumeValue", `${$("volumeSlider").value}%`);
});
$("volumeSlider").addEventListener("change", applyVolume);
$("volumeSlider").addEventListener("pointercancel", () => {
  appState.volumeDraft = false;
  appState.volumePointerId = null;
});
$("applyVolume").addEventListener("click", applyVolume);
$("unlockControl").addEventListener("click", unlockControl);
$("lockControl").addEventListener("click", lockControl);
$("teachActionSelect").addEventListener("change", updateControlButtons);
document.querySelectorAll(".control-command").forEach((button) => {
  button.addEventListener("click", () => openControlConfirmation(button));
});
$("controlConfirmForm").addEventListener("submit", submitControl);
$("controlConfirmDialog").addEventListener("close", () => {
  appState.pendingControl = null;
});
$("cancelControlCommand").addEventListener("click", () => {
  appState.pendingControl = null;
  $("controlConfirmDialog").close();
});
$("enableMotionControl").addEventListener(
  "click",
  openMotionEnableConfirmation,
);
$("disableMotionControl").addEventListener("click", () => {
  disableMotionControl();
});
$("motionStopButton").addEventListener("click", () => {
  emergencyStopMotion();
});
document.querySelectorAll(".motion-speed-button").forEach((button) => {
  button.addEventListener("click", () => selectMotionPreset(button));
});

document.querySelectorAll(".motion-pad-button").forEach((button) => {
  button.addEventListener("pointerdown", (event) => {
    if (button.disabled || !appState.motionEnabled) return;
    event.preventDefault();
    button.setPointerCapture?.(event.pointerId);
    appState.pointerMotionKeys.set(
      event.pointerId,
      button.dataset.motionKey,
    );
    applyMotionInput();
  });
  const releasePointer = (event) => {
    if (!appState.pointerMotionKeys.has(event.pointerId)) return;
    event.preventDefault();
    appState.pointerMotionKeys.delete(event.pointerId);
    applyMotionInput();
  };
  button.addEventListener("pointerup", releasePointer);
  button.addEventListener("pointercancel", releasePointer);
});

function isTypingTarget(target) {
  return (
    target instanceof HTMLElement &&
    (target.isContentEditable ||
      ["INPUT", "TEXTAREA", "SELECT"].includes(target.tagName))
  );
}

window.addEventListener("keydown", (event) => {
  const key = event.key.toLowerCase();
  if (!["w", "a", "s", "d", "q", "e"].includes(key) ||
      isTypingTarget(event.target) ||
      !appState.motionEnabled ||
      !motionBaseReady()) {
    return;
  }
  event.preventDefault();
  if (!appState.keyboardMotionKeys.has(key)) {
    appState.keyboardMotionKeys.add(key);
    applyMotionInput();
  }
});

window.addEventListener("keyup", (event) => {
  const key = event.key.toLowerCase();
  if (!["w", "a", "s", "d", "q", "e"].includes(key) ||
      !appState.keyboardMotionKeys.has(key)) {
    return;
  }
  event.preventDefault();
  appState.keyboardMotionKeys.delete(key);
  applyMotionInput();
});

window.addEventListener("blur", () => {
  if (appState.motionEnabled && appState.motionInputOwned) {
    emergencyStopMotion("窗口失焦，已自动停止运动");
  }
});

document.addEventListener("visibilitychange", () => {
  if (document.hidden && appState.motionEnabled && appState.motionInputOwned) {
    emergencyStopMotion("页面进入后台，已自动停止运动");
  }
});

window.addEventListener("g1:workspace-change", (event) => {
  if (event.detail?.workspace !== "console" && appState.motionEnabled) {
    disableMotionControl("已离开控制区，运动已自动停止");
  }
});

window.addEventListener("g1:console-region-change", (event) => {
  if (event.detail?.region !== "control" && appState.motionEnabled) {
    disableMotionControl("已离开控制区，运动已自动停止");
  }
});

window.addEventListener("pagehide", () => {
  if (!appState.motionEnabled) return;
  fetch("/api/control/velocity", {
    method: "POST",
    headers: sessionHeaders({ "Content-Type": "application/json" }),
    body: JSON.stringify({
      vx: 0,
      vy: 0,
      vyaw: 0,
      speed_mode: 0,
      active: false,
    }),
    keepalive: true,
  }).catch(() => {});
});

setInterval(() => {
  const stale =
    appState.lastMessageAt > 0 && Date.now() - appState.lastMessageAt > 2000;
  if (stale) {
    $("staleBanner").hidden = false;
    setConnection("offline", "遥测数据过期", "保留最后一次数据");
  }
}, 500);

window.addEventListener("ui-language-change", () => {
  renderRobotSwitcher();
  renderPcSession();
  if (appState.pcSession) renderPcInterfaces();
  if (appState.robotManifest) renderRobotManifest(appState.robotManifest);
  else if (appState.robotManifestError) renderRobotManifestFailure(appState.robotManifestError);
  else {
    renderRobotManifestPlaceholder(false);
    setRobotManifestState(manifestText("正在读取", "Loading"), "pending");
    renderRobotCapabilityStrip(null);
  }
});

initRobotSwitcher();
window.uniroboPcReady = initializePcSession().then(async () => {
  await loadRobotProducts();
  await loadRobotManifest();
  if (!appState.pcSession || appState.pcSession.interface) loadCustomerVoiceConfig();
  connect();
});
