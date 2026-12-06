#include "recorder.hpp"

#include "robot_hardware.hpp"
#include "odom.hpp"
#include "pros/rtos.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace {

constexpr const char *recordingPath = "/usd/recording.csv";
constexpr int samplePeriodMs = 10;
constexpr std::size_t motorCount = 9;
constexpr std::array<double, motorCount> motorMaxRpm = {
    600.0, 600.0, 600.0, 600.0, 200.0, 200.0, 200.0, 200.0, 200.0
};
constexpr double rpmOutlierTolerance = 1.1;
constexpr double replayHeadingKpPowerPerDegree = 1.45;
constexpr double replayHeadingCorrectionLimitPower = 50.0;

const std::array<MWrap *, motorCount> &recordedMotors() {
    static const std::array<MWrap *, motorCount> motors = {
        &devices.Motors.MOTOR_L1,
        &devices.Motors.MOTOR_L2,
        &devices.Motors.MOTOR_R1,
        &devices.Motors.MOTOR_R2,
        &devices.Motors.MOTOR_INTAKE_11W,
        &devices.Motors.MOTOR_CASCADE_11WR,
        &devices.Motors.MOTOR_CASCADE_11WL,
        &devices.Motors.MOTOR_SCORE_OPEN,
        &devices.Motors.MOTOR_SCORE_ROLL
    };
    return motors;
}

const std::array<const char *, motorCount> motorNames = {
    "left_front", "left_rear", "right_front", "right_rear", "intake",
    "cascade_right", "cascade_left", "score_open", "score_roll"
};

std::atomic<bool> recordingRequested{false};
std::atomic<bool> recordingActive{false};
pros::Task *recordingTask = nullptr;

bool writeHeader(FILE *file) {
    if (std::fprintf(file, "timestamp_ms,x_in,y_in,heading_rad") < 0) return false;
    for (const char *name : motorNames) {
        if (std::fprintf(file, ",%s_position_deg,%s_velocity_rpm,%s_voltage_mv",
                         name, name, name) < 0) {
            return false;
        }
        if (std::fprintf(file, ",%s_command_mode,%s_command_value,%s_command_velocity",
                         name, name, name) < 0) {
            return false;
        }
    }
    return std::fputc('\n', file) != EOF && std::fflush(file) == 0;
}

bool writeSample(FILE *file, std::uint32_t timestamp) {
    if (std::fprintf(file, "%u,%.4f,%.4f,%.6f",
                     timestamp,
                     static_cast<double>(globalXIn.load()),
                     static_cast<double>(globalYIn.load()),
                     static_cast<double>(globalHeading.load())) < 0) {
        return false;
    }

    for (MWrap *motor : recordedMotors()) {
        MWrap::CommandMode mode;
        double value = 0.0;
        int velocity = 0;
        motor->readCommand(mode, value, velocity);
        if (!motor->motor ||
            std::fprintf(file, ",%.2f,%.2f,%d",
                         motor->motor->get_position(),
                         motor->motor->get_actual_velocity(),
                         motor->motor->get_voltage()) < 0 ||
            std::fprintf(file, ",%d,%.2f,%d",
                         static_cast<int>(mode), value, velocity) < 0) {
            return false;
        }
    }
    return std::fputc('\n', file) != EOF &&
           std::fflush(file) == 0;
}

bool parseReplaySample(const char *line, unsigned int &timestamp,
                       double &xIn, double &yIn, double &headingRad,
                       std::array<int, motorCount> &modes,
                       std::array<double, motorCount> &values,
                       std::array<int, motorCount> &velocities,
                       std::array<double, motorCount> &actualVelocities,
                       bool &hasActualVelocities) {
    std::size_t commaCount = 0;
    for (const char *character = line; *character != '\0'; ++character) {
        if (*character == ',') ++commaCount;
    }
    if (commaCount != 30 && commaCount != 39) return false;
    hasActualVelocities = commaCount == 39;

    const char *cursor = line;
    const auto parseField = [&cursor](double &value) {
        char *end = nullptr;
        value = std::strtod(cursor, &end);
        if (end == cursor || !std::isfinite(value)) return false;
        if (*end == ',') {
            cursor = end + 1;
            return true;
        }
        if (*end == '\0') {
            cursor = end;
            return true;
        }
        return false;
    };

    double timestampValue = 0.0;
    if (!parseField(timestampValue) || std::trunc(timestampValue) != timestampValue ||
        timestampValue < 0.0 || timestampValue > 2147483647.0 ||
        !parseField(xIn) || !parseField(yIn) || !parseField(headingRad)) {
        return false;
    }
    timestamp = static_cast<unsigned int>(timestampValue);

    for (std::size_t i = 0; i < motorCount; ++i) {
        double mode = 0.0;
        double commandVelocity = 0.0;
        if (!parseField(mode) || std::trunc(mode) != mode ||
            mode < 0.0 || mode > 2.0 || !parseField(values[i]) ||
            !parseField(commandVelocity) ||
            std::trunc(commandVelocity) != commandVelocity ||
            commandVelocity < 0.0 || commandVelocity > 600.0 ||
            (hasActualVelocities && !parseField(actualVelocities[i]))) {
            return false;
        }
        modes[i] = static_cast<int>(mode);
        velocities[i] = static_cast<int>(commandVelocity);
        if (modes[i] == 0 && values[i] != 0.0) return false;
        if (modes[i] == 1 &&
            (values[i] < -255.0 || values[i] > 255.0 ||
             std::trunc(values[i]) != values[i])) return false;
        if (modes[i] == 2 && velocities[i] == 0) return false;
    }
    return *cursor == '\0';
}

void applyMotorCommands(const std::array<int, motorCount> &modes,
                        const std::array<double, motorCount> &values,
                        const std::array<int, motorCount> &velocities,
                        const std::array<double, motorCount> &actualVelocities,
                        bool hasActualVelocities,
                        double headingErrorRadians) {
    const auto &motors = recordedMotors();
    const bool driveMotorsPowered =
        modes[0] == static_cast<int>(MWrap::CommandMode::Power) &&
        modes[1] == static_cast<int>(MWrap::CommandMode::Power) &&
        modes[2] == static_cast<int>(MWrap::CommandMode::Power) &&
        modes[3] == static_cast<int>(MWrap::CommandMode::Power);
    const double headingCorrectionPower = driveMotorsPowered
        ? std::max(-replayHeadingCorrectionLimitPower,
                   std::min(replayHeadingCorrectionLimitPower,
                            headingErrorRadians * replayHeadingKpPowerPerDegree *
                                180.0 / ODOM_PI))
        : 0.0;

    for (std::size_t i = 0; i < motorCount; ++i) {
        if (modes[i] == static_cast<int>(MWrap::CommandMode::Brake)) {
            motors[i]->motor->brake();
        } else if (modes[i] == static_cast<int>(MWrap::CommandMode::Power)) {
            if (hasActualVelocities) {
                double targetVelocity = actualVelocities[i];
                if (i < 4) {
                    const double direction = i < 2 ? -1.0 : 1.0;
                    targetVelocity += direction * headingCorrectionPower *
                                      motorMaxRpm[i] / 127.0;
                    targetVelocity = std::max(
                        -motorMaxRpm[i],
                        std::min(motorMaxRpm[i], targetVelocity));
                }
                motors[i]->motor->move_velocity(
                    static_cast<int>(std::lround(targetVelocity)));
            } else {
                double targetPower = values[i];
                if (i < 4) {
                    targetPower += (i < 2 ? -1.0 : 1.0) *
                                   headingCorrectionPower;
                }
                motors[i]->motor->move(static_cast<int>(std::lround(
                    std::max(-127.0, std::min(127.0, targetPower)))));
            }
        } else {
            motors[i]->motor->move_absolute(values[i], velocities[i]);
        }
    }
}

void stopRecordedMotors() {
    for (MWrap *motor : recordedMotors()) {
        if (motor->motor) motor->motor->brake();
    }
}

void recordLoop() {
    FILE *file = nullptr;
    std::uint32_t startTime = 0;

    while (true) {
        if (recordingRequested.load() && !file) {
            if (pros::usd::is_installed()) {
                file = std::fopen(recordingPath, "w");
                if (file) {
                    if (writeHeader(file)) {
                        startTime = pros::millis();
                        recordingActive.store(true);
                    } else {
                        std::printf("Recorder: could not write the CSV header.\n");
                        std::fclose(file);
                        file = nullptr;
                        recordingRequested.store(false);
                    }
                } else {
                    std::printf("Recorder: could not open %s.\n", recordingPath);
                    recordingRequested.store(false);
                }
            } else {
                recordingRequested.store(false);
            }
        }

        if (!recordingRequested.load() && file) {
            std::fclose(file);
            file = nullptr;
            recordingActive.store(false);
        }

        if (file) {
            if (!writeSample(file, pros::millis() - startTime)) {
                std::printf("Recorder: failed while writing %s.\n", recordingPath);
                recordingRequested.store(false);
            }
        }

        pros::delay(samplePeriodMs);
    }
}

} // namespace

namespace recorder {

bool is_recording() {
    return recordingActive.load();
}

bool is_requested() {
    return recordingRequested.load();
}

bool start() {
    if (!pros::usd::is_installed()) return false;
    startOdometryTask();
    recordingRequested.store(true);
    return true;
}

void stop() {
    recordingRequested.store(false);
}

void toggle() {
    if (recordingRequested.load()) {
        stop();
    } else {
        start();
    }
}

bool replay_commands(const char *samples) {
    if (samples == nullptr) {
        std::printf("Recorder: no recorded samples were provided.\n");
        stopRecordedMotors();
        return false;
    }

    const char *firstLine = samples;
    while (*firstLine == '\r' || *firstLine == '\n' || *firstLine == ' ' ||
           *firstLine == '\t') {
        ++firstLine;
    }

    const char *firstLineEnd = std::strpbrk(firstLine, "\r\n");
    const std::size_t firstLineLength =
        firstLineEnd == nullptr
            ? std::strlen(firstLine)
            : static_cast<std::size_t>(firstLineEnd - firstLine);
    std::array<char, 1024> firstLineBuffer{};
    unsigned int firstTimestamp = 0;
    double firstXIn = 0.0;
    double firstYIn = 0.0;
    double firstHeadingRad = 0.0;
    std::array<int, motorCount> firstModes{};
    std::array<double, motorCount> firstValues{};
    std::array<int, motorCount> firstVelocities{};
    std::array<double, motorCount> firstActualVelocities{};
    bool hasActualVelocities = false;
    if (*firstLine == '\0' || firstLineLength == 0 ||
        firstLineLength >= firstLineBuffer.size()) {
        std::printf("Recorder: first recorded sample is empty or too long.\n");
        stopRecordedMotors();
        return false;
    }
    std::memcpy(firstLineBuffer.data(), firstLine, firstLineLength);
    if (!parseReplaySample(firstLineBuffer.data(), firstTimestamp,
                           firstXIn, firstYIn,
                           firstHeadingRad, firstModes, firstValues,
                           firstVelocities, firstActualVelocities,
                           hasActualVelocities)) {
        std::printf("Recorder: recorded samples are malformed.\n");
        stopRecordedMotors();
        return false;
    }

    odomSetPose(firstXIn, firstYIn, firstHeadingRad);
    startOdometryTask();
    const std::uint32_t startTime = pros::millis();
    const char *line = firstLine;
    std::size_t sampleCount = 0;
    std::array<double, motorCount> lastSafeMotorVelocities{};

    while (*line != '\0') {
        while (*line == '\r' || *line == '\n' || *line == ' ' || *line == '\t') {
            ++line;
        }
        if (*line == '\0') break;

        const char *lineEnd = std::strpbrk(line, "\r\n");
        const std::size_t lineLength =
            lineEnd == nullptr ? std::strlen(line) : static_cast<std::size_t>(lineEnd - line);
        std::array<char, 1024> lineBuffer{};
        if (lineLength == 0 || lineLength >= lineBuffer.size()) {
            std::printf("Recorder: recorded sample line is too long.\n");
            stopRecordedMotors();
            return false;
        }
        std::memcpy(lineBuffer.data(), line, lineLength);

        unsigned int timestamp = 0;
        double xIn = 0.0;
        double yIn = 0.0;
        double headingRad = 0.0;
        std::array<int, motorCount> modes{};
        std::array<double, motorCount> values{};
        std::array<int, motorCount> velocities{};
        std::array<double, motorCount> actualVelocities{};
        bool sampleHasActualVelocities = false;
        if (!parseReplaySample(lineBuffer.data(), timestamp, xIn, yIn,
                               headingRad, modes, values, velocities,
                               actualVelocities, sampleHasActualVelocities) ||
            sampleHasActualVelocities != hasActualVelocities) {
            std::printf("Recorder: recorded sample is malformed.\n");
            stopRecordedMotors();
            return false;
        }

        if (hasActualVelocities) {
            for (std::size_t i = 0; i < motorCount; ++i) {
                if (modes[i] != static_cast<int>(MWrap::CommandMode::Power)) {
                    actualVelocities[i] = 0.0;
                    lastSafeMotorVelocities[i] = 0.0;
                    continue;
                }

                if (std::fabs(actualVelocities[i]) >
                    motorMaxRpm[i] * rpmOutlierTolerance) {
                    actualVelocities[i] = lastSafeMotorVelocities[i];
                } else {
                    actualVelocities[i] = std::max(
                        -motorMaxRpm[i],
                        std::min(motorMaxRpm[i], actualVelocities[i]));
                    lastSafeMotorVelocities[i] = actualVelocities[i];
                }
            }
        }

        while (static_cast<std::int32_t>(pros::millis() - startTime) <
               static_cast<std::int32_t>(timestamp)) {
            pros::delay(1);
        }
        applyMotorCommands(modes, values, velocities, actualVelocities,
                           hasActualVelocities,
                           headingRad - static_cast<double>(globalHeading.load()));
        ++sampleCount;
        line = lineEnd == nullptr ? line + lineLength : lineEnd;
    }

    stopRecordedMotors();
    std::printf("Recorder: replayed %u samples.\n",
                static_cast<unsigned int>(sampleCount));
    return true;
}

void create_button(lv_obj_t *parent) {
    lv_obj_t *panel = lv_obj_create(parent);
    lv_obj_set_size(panel, 196, 70);
    lv_obj_align(panel, LV_ALIGN_BOTTOM_RIGHT, -8, -8);
    lv_obj_clear_flag(panel, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *title = lv_label_create(panel);
    lv_label_set_text(title, "Driver recorder");
    lv_obj_align(title, LV_ALIGN_TOP_LEFT, 8, 2);

    lv_obj_t *button = lv_btn_create(panel);
    lv_obj_set_size(button, 178, 34);
    lv_obj_align(button, LV_ALIGN_BOTTOM_MID, 0, -4);

    lv_obj_set_style_bg_color(button, lv_color_make(55, 115, 255), LV_PART_MAIN);
    lv_obj_set_style_bg_color(button, lv_color_make(255, 50, 50), LV_PART_MAIN | LV_STATE_CHECKED);
    lv_obj_set_style_text_color(button, lv_color_make(255, 255, 255), LV_PART_MAIN);
    lv_obj_set_style_border_opa(button, LV_OPA_0, 0);
    lv_obj_set_style_radius(button, 8, 0);

    lv_obj_t *label = lv_label_create(button);
    lv_label_set_text(label, "START RECORDING");
    lv_obj_center(label);
    lv_obj_set_user_data(button, label);
    lv_obj_add_event_cb(
        button,
        [](lv_event_t *event) {
            lv_obj_t *target = lv_event_get_target(event);
            lv_obj_t *recordingLabel =
                static_cast<lv_obj_t *>(lv_obj_get_user_data(target));

            const bool wasRecording = recorder::is_requested();
            if (wasRecording) {
                recorder::stop();
            } else {
                if (!recorder::start()) {
                    return;
                }
            }

            const bool nowRecording = recorder::is_requested();
            lv_label_set_text(
                recordingLabel,
                nowRecording ? "STOP RECORDING" : "START RECORDING"
            );

            if (nowRecording) {
                lv_obj_add_state(target, LV_STATE_CHECKED);
            } else {
                lv_obj_clear_state(target, LV_STATE_CHECKED);
            }
        },
        LV_EVENT_CLICKED,
        nullptr
    );
}

} // namespace recorder

void initializeRecorderTask() {
    if (!recordingTask) recordingTask = new pros::Task(recordLoop, "Recorder");
}
