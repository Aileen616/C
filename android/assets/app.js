"use strict";

const find = id => document.getElementById(id);
const bridge = window.H7;
const devices = find("devices");
const linkState = find("link-state");
const connect = find("connect");
const notice = find("notice");
const directions = [...document.querySelectorAll("[data-dir]")];
const levels = [...document.querySelectorAll("[data-level]")];
const wheels = [...document.querySelectorAll(".wheel")];
const counts = [...document.querySelectorAll("dd")];
const apply = find("apply");
const stop = find("stop");
const read = find("read");
const phases = {
  offline: "等待连接", connecting: "验证固件", calibrate: "请应用轮组配置",
  ready: "可驾驶", pressed: "等待小车确认", moving: "小车已接收指令", stopping: "等待停车确认"
};
let link = "offline";
let phase = "offline";
let level = 1;
let hold = null;
let dirty = true;
let applying = false;
let reading = false;

const armRows = [...document.querySelectorAll(".arm-axis")];
const armMin = [4, 0, 0, 0];
const armMax = [179, 180, 180, 180];
let armSupported = false, armEnabled = false, armMoving = false, armPending = false;
let armAngles = null;

function renderArm(idle) {
  const online = link === "connected";
  const canSend = idle && armSupported && armAngles && !armPending && !applying && !reading;
  const canAdjust = canSend && armEnabled;
  find("arm-state").textContent = !online ? "等待连接" : !armSupported ? "当前固件未支持" :
    !armAngles ? "读取状态" : armPending ? "等待确认" : !armEnabled ? "等待启用" :
    armMoving ? "向目标角移动" : "指令已到位";
  find("arm-home").textContent = armEnabled ? "回到 HOME" : "启用并回位";
  find("arm-home").disabled = !canSend;
  find("arm-hold").disabled = !online || !armSupported || (!armPending && !armEnabled);
  find("grip-open").disabled = find("grip-close").disabled = !canAdjust;
  armRows.forEach((row, axis) => {
    const angle = armAngles && armEnabled ? armAngles[axis] : null;
    row.querySelector("output").textContent = angle === null ? "—" : angle + "°";
    row.querySelector('[data-sign="-1"]').disabled = !canAdjust || angle <= armMin[axis];
    row.querySelector('[data-sign="1"]').disabled = !canAdjust || angle >= armMax[axis];
  });
}

function sendArm(axis, angle) {
  if (!bridge?.arm(axis, angle)) return;
  armPending = true;
  notice.textContent = "";
  render();
}

armRows.forEach((row, axis) => {
  for (const button of row.querySelectorAll("button")) button.onclick = () => {
    const delta = Number(button.dataset.sign) * Number(find("arm-step").value);
    sendArm(axis, Math.min(armMax[axis], Math.max(armMin[axis], armAngles[axis] + delta)));
  };
});
find("arm-home").onclick = () => sendArm(-1, 0);
find("grip-open").onclick = () => sendArm(3, 0);
find("grip-close").onclick = () => sendArm(3, 60);
find("arm-hold").onclick = () => release(true);

function getConfig() {
  let mask = 0, invert = 0;
  for (const wheel of wheels) {
    const bit = Number(wheel.dataset.bit);
    if (wheel.querySelector(".mask").checked) mask |= bit;
    if (wheel.querySelector(".invert").checked) invert |= bit;
  }
  return { mask, invert };
}

function render() {
  const online = link === "connected";
  const idle = online && (phase === "ready" || phase === "calibrate") && !hold;
  renderArm(idle);
  const busy = armPending || armMoving || Boolean(hold) || applying || phase === "pressed" || phase === "moving" || phase === "stopping";
  linkState.dataset.link = link;
  linkState.lastChild.textContent = { offline: "未连接", connecting: "连接中", connected: "已连接" }[link];
  connect.textContent = link === "offline" ? "连接" : "断开";
  connect.disabled = link === "offline" && !devices.value;
  devices.disabled = link !== "offline";
  document.querySelector(".drive").dataset.phase = phase;
  find("drive-state").textContent = phases[phase === "ready" && dirty ? "calibrate" : phase];
  find("config-state").textContent = applying ? "等待回读" : dirty ? "待应用" : "已应用";
  for (const button of directions) {
    // 继续接收当前按钮的 pointerup，其它方向在本次按压结束前锁定。
    button.disabled = hold ? button !== hold.button : !(idle && !armPending && !armMoving && phase === "ready" && !dirty && !applying && !reading);
  }
  for (const button of levels) {
    button.disabled = busy;
    button.setAttribute("aria-pressed", String(Number(button.dataset.level) === level));
  }
  stop.disabled = !online;
  read.disabled = !idle || applying || reading;
  apply.disabled = armPending || armMoving || !idle || applying || reading || getConfig().mask === 0;
  for (const wheel of wheels) for (const check of wheel.querySelectorAll("input")) check.disabled = busy;
}

function release(sendStop) {
  if (hold) {
    const { button, pointer } = hold;
    hold = null;
    button.classList.remove("held");
    if (typeof pointer === "number" && button.hasPointerCapture(pointer)) button.releasePointerCapture(pointer);
  }
  if (sendStop && link === "connected") {
    phase = "stopping";
    bridge.stop();
  }
  render();
}

function press(button, pointer) {
  if (hold || button.disabled || dirty || phase !== "ready") return;
  if (!bridge.begin(Number(button.dataset.dir), level)) return;
  notice.textContent = "";
  hold = { button, pointer };
  button.classList.add("held");
  phase = "pressed";
  render();
}

for (const button of directions) {
  button.addEventListener("pointerdown", event => {
    if (!event.isPrimary || event.button !== 0) return;
    event.preventDefault();
    press(button, event.pointerId);
    if (hold?.pointer === event.pointerId) button.setPointerCapture(event.pointerId);
  });
  button.addEventListener("pointermove", event => {
    if (hold?.pointer !== event.pointerId) return;
    const rect = button.getBoundingClientRect();
    if (event.clientX < rect.left || event.clientX > rect.right || event.clientY < rect.top || event.clientY > rect.bottom) {
      release(true);
    }
  });
  for (const type of ["pointerup", "pointercancel", "lostpointercapture"]) {
    button.addEventListener(type, event => { if (hold?.pointer === event.pointerId) release(true); });
  }
  button.addEventListener("contextmenu", event => event.preventDefault());
  button.addEventListener("keydown", event => {
    if (event.code !== "Space" && event.code !== "Enter") return;
    event.preventDefault();
    if (!event.repeat) press(button, event.code);
  });
  button.addEventListener("keyup", event => { if (hold?.pointer === event.code) release(true); });
  button.addEventListener("blur", () => {
    if (hold?.button === button && typeof hold.pointer === "string") release(true);
  });
}

setInterval(() => { if (hold && document.visibilityState === "visible") bridge.touch(); }, 45);
window.addEventListener("blur", () => { if (hold) release(true); });
window.addEventListener("pagehide", () => { if (hold) release(true); });
document.addEventListener("visibilitychange", () => { if (hold && document.hidden) release(true); });

find("settings").onclick = () => bridge?.settings();
find("refresh").onclick = () => bridge?.devices();
devices.onchange = render;
connect.onclick = () => {
  notice.textContent = "";
  if (link === "offline") bridge.connect(devices.value);
  else {
    release(false);
    phase = "stopping";
    render();
    bridge.disconnect();
  }
};
stop.onclick = () => release(true);
for (const button of levels) button.onclick = () => { level = Number(button.dataset.level); render(); };
find("wheels").onchange = () => { dirty = true; render(); };
apply.onclick = () => {
  const { mask, invert } = getConfig();
  if (!bridge.configure(mask, invert)) return;
  notice.textContent = "";
  applying = true;
  render();
};
read.onclick = () => {
  if (!bridge.encoders()) return;
  reading = true;
  render();
};

window.remoteEvent = (kind, value) => {
  switch (kind) {
    case "devices": {
      const old = devices.value;
      const list = JSON.parse(value);
      devices.replaceChildren(new Option("选择已配对设备", ""));
      for (const device of list) {
        devices.add(new Option(device.name + " · " + device.address.slice(-5), device.address));
      }
      devices.value = list.some(device => device.address === old) ? old :
        (list.find(device => /JDY[- ]?31/i.test(device.name))?.address || "");
      break;
    }
    case "connecting":
      link = "connecting";
      phase = "connecting";
      dirty = true;
      level = 1;
      notice.textContent = "";
      counts.forEach(count => { count.textContent = "—"; });
      break;
    case "armAck":
    case "armState": {
      const [enabled, moving, ...angles] = value.split(",").map(Number);
      armEnabled = Boolean(enabled);
      armMoving = Boolean(moving);
      armAngles = angles;
      if (kind === "armAck") armPending = false;
      break;
    }
    case "identified":
      armSupported = value === "arm";
      link = "connected";
      break;
    case "phase":
      phase = value;
      if (phase === "stopping") armPending = false;
      if (phase === "stopping" || phase === "calibrate") release(false);
      if (phase === "calibrate") dirty = true;
      if (phase === "ready" && applying) {
        dirty = false;
        applying = false;
        find("calibration").open = false;
      }
      break;
    case "encoders": {
      // 固件回读顺序为左前、左后、右前、右后。
      const data = value.split(",");
      [0, 2, 1, 3].forEach((index, i) => { counts[i].textContent = data[index]; });
      reading = false;
      break;
    }
    case "encoderError":
      reading = false;
      notice.textContent = value;
      break;
    case "notice":
      notice.textContent = value;
      break;
    case "disconnected":
      release(false);
      link = "offline";
      armSupported = armEnabled = armMoving = armPending = false;
      armAngles = null;
      phase = "offline";
      dirty = true;
      applying = reading = false;
      find("calibration").open = true;
      break;
  }
  render();
};

render();
