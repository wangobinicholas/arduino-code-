const stateMap = ["Normal", "Warning", "Emergency"];
const ledLabels = {
  "-1": "Auto",
  "0": "Calm / Blue",
  "1": "Warning / Yellow",
  "2": "Alert / Green",
};
const overrideLabels = {
  "-1": "Auto",
  "0": "Off",
  "1": "On",
};

const pill = document.getElementById("statePill");
const hrValue = document.getElementById("hrValue");
const spo2Value = document.getElementById("spo2Value");
const gsrValue = document.getElementById("gsrValue");
const motionValue = document.getElementById("motionValue");
const warningText = document.getElementById("warningText");
const emergencyText = document.getElementById("emergencyText");
const wifiRssi = document.getElementById("wifiRssi");
const chipDetect = document.getElementById("chipDetect");
const chipFall = document.getElementById("chipFall");
const chipSOS = document.getElementById("chipSOS");
const chipCloud = document.getElementById("chipCloud");
const ledStatus = document.getElementById("ledStatus");
const buzzerStatus = document.getElementById("buzzerStatus");
const vibrationStatus = document.getElementById("vibrationStatus");
const lastUpdated = document.getElementById("lastUpdated");
const toastTemplate = document.getElementById("toastTemplate");

async function fetchStatus() {
  try {
    const response = await fetch("/api/status");
    if (!response.ok) throw new Error(`HTTP ${response.status}`);
    const data = await response.json();
    renderStatus(data);
  } catch (error) {
    pill.textContent = "Offline";
    pill.className = "pill emergency";
    showToast("Lost connection to ESP8266");
    console.error(error);
  }
}

function renderStatus(data) {
  const stateLabel = stateMap[data.state] ?? "Unknown";
  pill.textContent = stateLabel;
  pill.className = `pill ${stateLabel.toLowerCase()}`;

  hrValue.textContent = data.heartRate > 0 ? data.heartRate : "--";
  spo2Value.textContent = data.spo2 > 0 ? data.spo2 : "--";
  gsrValue.textContent = Number.isFinite(data.gsr) ? data.gsr : "--";
  motionValue.textContent = Number.isFinite(data.motion)
    ? data.motion.toFixed(2)
    : "--";

  warningText.textContent = data.warning?.length ? data.warning : "None";
  emergencyText.textContent = data.emergency?.length ? data.emergency : "None";
  wifiRssi.textContent = `Wi-Fi: ${data.wifiRssi ?? "--"} dBm`;

  chipDetect.classList.toggle("active", Boolean(data.sensorDetecting));
  chipFall.classList.toggle("active", Boolean(data.fallDetected));
  chipFall.classList.toggle("danger", Boolean(data.fallDetected));
  chipSOS.classList.toggle("active", Boolean(data.sosLatched));
  chipSOS.classList.toggle("danger", Boolean(data.sosLatched));
  chipCloud.classList.toggle("active", Boolean(data.cloudSync));

  ledStatus.textContent = ledLabels[data.ledOverride ?? -1] ?? "Unknown";
  buzzerStatus.textContent =
    overrideLabels[data.buzzerOverride ?? -1] ?? "Unknown";
  vibrationStatus.textContent =
    overrideLabels[data.vibrationOverride ?? -1] ?? "Unknown";

  const timestamp = new Date().toLocaleTimeString();
  lastUpdated.textContent = `Last update: ${timestamp}`;
}

async function sendAction(action) {
  try {
    const response = await fetch("/api/control", {
      method: "POST",
      headers: {
        "Content-Type": "application/x-www-form-urlencoded",
      },
      body: `action=${encodeURIComponent(action)}`,
    });
    if (!response.ok) throw new Error(`HTTP ${response.status}`);
    showToast(`Action executed: ${action}`);
  } catch (error) {
    showToast(`Failed: ${action}`);
    console.error(error);
  }
}

function showToast(message) {
  if (!toastTemplate) return;
  const toast = toastTemplate.content.firstElementChild.cloneNode(true);
  toast.textContent = message;
  document.body.appendChild(toast);
  setTimeout(() => toast.remove(), 3100);
}

document.querySelectorAll("button[data-action]").forEach((button) => {
  button.addEventListener("click", () => {
    const action = button.dataset.action;
    sendAction(action);
  });
});

setInterval(fetchStatus, 1000);
fetchStatus();
