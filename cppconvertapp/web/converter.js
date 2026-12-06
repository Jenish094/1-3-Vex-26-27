const minTravelDistanceInches = 1;
const minHeadingChangeRadians = 0.12;
const pi = Math.PI;
const motorCount = 9;
const telemetryFieldsPerMotor = 6;
const motorRecordingFieldCount = 4 + motorCount * telemetryFieldsPerMotor;
const motorMaxRpm = [600, 600, 600, 600, 200, 200, 200, 200, 200];
const rpmOutlierTolerance = 1.1;

const fileInput = document.querySelector("#recording");
const convertButton = document.querySelector("#convert");
const downloadButton = document.querySelector("#download");
const output = document.querySelector("#output");
const status = document.querySelector("#status");
let selectedFile = null;
let generatedCode = "";

function parseLine(line) {
  return line.split(",").map((field) => field.trim());
}

function parseRecording(text) {
  const lines = text.split(/\r?\n/).filter((line) => line.trim() !== "");
  if (lines.length < 2) throw new Error("The CSV does not contain any samples.");

  const samples = [];
  const lastSafeMotorVelocities = Array(motorCount).fill(0);
  for (const line of lines.slice(1)) {
    const fields = parseLine(line);
    if ((fields.length !== 4 && fields.length < motorRecordingFieldCount)
      || fields.slice(0, 4).some((field) => field === "")) continue;

    const sample = {
      timestamp: Number(fields[0]),
      xIn: Number(fields[1]),
      yIn: Number(fields[2]),
      headingRad: Number(fields[3]),
      hasMotorData: fields.length >= motorRecordingFieldCount,
      motorCommands: [],
      motorActualVelocities: []
    };
    if (/^[+-]?\d+$/.test(fields[0])
      && Number.isSafeInteger(sample.timestamp)
      && sample.timestamp >= 0
      && sample.timestamp <= 2147483647
      && Number.isFinite(sample.xIn)
      && Number.isFinite(sample.yIn)
      && Number.isFinite(sample.headingRad)) {
      if (sample.hasMotorData) {
        let validMotorData = true;
        for (let motor = 0; motor < motorCount; motor += 1) {
          const field = 4 + motor * telemetryFieldsPerMotor;
          const position = Number(fields[field]);
          const velocity = Number(fields[field + 1]);
          const motorVoltage = Number(fields[field + 2]);
          const mode = Number(fields[field + 3]);
          const value = Number(fields[field + 4]);
          const commandVelocity = Number(fields[field + 5]);
          if (!Number.isFinite(position) || !Number.isFinite(velocity)
            || !Number.isInteger(motorVoltage) || motorVoltage < -12000
            || motorVoltage > 12000 || !Number.isInteger(mode) || mode < 0
            || mode > 2 || !Number.isFinite(value)
            || !Number.isInteger(commandVelocity) || commandVelocity < 0
            || commandVelocity > 600
            || (mode === 1 && (!Number.isInteger(value) || value < -255 || value > 255))
            || (mode === 0 && value !== 0)
            || (mode === 2 && commandVelocity === 0)) {
            validMotorData = false;
            break;
          }
          sample.motorCommands.push({ mode, value, velocity: commandVelocity });
          sample.motorActualVelocities.push(velocity);
        }
        if (!validMotorData) continue;
      }
      if (samples.length > 0 && sample.hasMotorData !== samples[0].hasMotorData) {
        throw new Error("The CSV mixes pose-only and motor recordings.");
      }
      if (samples.length > 0 && sample.timestamp < samples[samples.length - 1].timestamp) {
        throw new Error("Recording timestamps must be nondecreasing.");
      }
      if (sample.hasMotorData) {
        for (let motor = 0; motor < motorCount; motor += 1) {
          if (sample.motorCommands[motor].mode !== 1) {
            sample.motorActualVelocities[motor] = 0;
            lastSafeMotorVelocities[motor] = 0;
            continue;
          }

          const actualVelocity = sample.motorActualVelocities[motor];
          if (Math.abs(actualVelocity) > motorMaxRpm[motor] * rpmOutlierTolerance) {
            sample.motorActualVelocities[motor] = lastSafeMotorVelocities[motor];
          } else {
            sample.motorActualVelocities[motor] = Math.max(
              -motorMaxRpm[motor],
              Math.min(motorMaxRpm[motor], actualVelocity)
            );
            lastSafeMotorVelocities[motor] = sample.motorActualVelocities[motor];
          }
        }
      }
      samples.push(sample);
    }
  }

  if (samples.length === 0) throw new Error("The CSV contains no valid samples.");
  return samples;
}

function distanceBetween(a, b) {
  return Math.hypot(b.xIn - a.xIn, b.yIn - a.yIn);
}

function headingChangeBetween(a, b) {
  let change = b.headingRad - a.headingRad;
  while (change > pi) change -= 2 * pi;
  while (change < -pi) change += 2 * pi;
  return Math.abs(change);
}

function convertRecording(text) {
  const samples = parseRecording(text);
  if (samples[0].hasMotorData) {
    const lines = [
      '#include "main.h"',
      '#include "recorder.hpp"',
      "",
      "namespace auton {",
      "",
      "void recorded_routine() {",
      "    isAuton = true;",
      '    const char *recorded_samples = R"REC('
    ];

    for (const sample of samples) {
      const commandFields = sample.motorCommands
        .flatMap((command, motor) => [
          command.mode,
          command.value.toFixed(4),
          command.velocity,
          sample.motorActualVelocities[motor].toFixed(2)
        ]);
      lines.push(`        ${sample.timestamp},${sample.xIn.toFixed(4)},${sample.yIn.toFixed(4)},${sample.headingRad.toFixed(6)},${commandFields.join(",")}`);
    }

    lines.push(
      '    )REC";',
      "    recorder::replay_commands(recorded_samples);",
      "    isAuton = false;",
      "}",
      "",
      "} // namespace auton",
      ""
    );
    return { code: lines.join("\n"), count: samples.length, hasMotorData: true };
  }

  const filtered = [samples[0]];
  for (const candidate of samples.slice(1)) {
    const last = filtered[filtered.length - 1];
    if (distanceBetween(last, candidate) >= minTravelDistanceInches
      || headingChangeBetween(last, candidate) >= minHeadingChangeRadians) {
      filtered.push(candidate);
    }
  }

  const lines = [
    '#include "main.h"',
    '#include "odom.hpp"',
    "",
    "namespace auton {",
    "",
    "void recorded_routine() {",
    "    isAuton = true;"
  ];

  if (filtered.length >= 2) {
    const playbackTimeoutMs = Math.max(15000, samples[samples.length - 1].timestamp + 5000);
    lines.push('    const char *recorded_path = R"(');
    for (const sample of filtered) {
      lines.push(`        ${sample.xIn.toFixed(2)} ${sample.yIn.toFixed(2)}`);
    }
    lines.push(')";', `    robot.follow(recorded_path, ${playbackTimeoutMs}.0);`);
  } else {
    const sample = filtered[0];
    lines.push(`    odomSetPose(${sample.xIn.toFixed(6)}, ${sample.yIn.toFixed(6)}, ${sample.headingRad.toFixed(6)});`);
  }

  lines.push("    isAuton = false;", "}", "", "} // namespace auton", "");
  return { code: lines.join("\n"), count: filtered.length, hasMotorData: false };
}

fileInput.addEventListener("change", () => {
  selectedFile = fileInput.files[0] || null;
  convertButton.disabled = !selectedFile;
  downloadButton.disabled = true;
  output.value = "";
  status.textContent = selectedFile ? selectedFile.name : "";
});

convertButton.addEventListener("click", async () => {
  if (!selectedFile) return;
  try {
    const result = convertRecording(await selectedFile.text());
    generatedCode = result.code;
    output.value = generatedCode;
    downloadButton.disabled = false;
    status.textContent = result.hasMotorData
      ? `Converted ${result.count} timestamped motor and IMU samples.`
      : `Converted ${result.count} filtered odometry points.`;
  } catch (error) {
    generatedCode = "";
    output.value = "";
    downloadButton.disabled = true;
    status.textContent = error.message;
  }
});

downloadButton.addEventListener("click", () => {
  const link = document.createElement("a");
  link.href = URL.createObjectURL(new Blob([generatedCode], { type: "text/plain" }));
  link.download = "recorded_auton.cpp";
  link.click();
  URL.revokeObjectURL(link.href);
});
