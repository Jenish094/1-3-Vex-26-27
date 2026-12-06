#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {

constexpr double minTravelDistanceInches = 1.0;
constexpr double minHeadingChangeRadians = 0.12;
constexpr double pi = 3.14159265358979323846;
constexpr std::size_t motorCount = 9;
constexpr std::size_t telemetryFieldsPerMotor = 6;
constexpr std::size_t motorRecordingFieldCount =
    4 + motorCount * telemetryFieldsPerMotor;
constexpr std::array<double, motorCount> motorMaxRpm = {
    600.0, 600.0, 600.0, 600.0, 200.0, 200.0, 200.0, 200.0, 200.0
};
constexpr double rpmOutlierTolerance = 1.1;

struct MotorCommand {
    int mode = 0;
    double value = 0.0;
    int velocity = 0;
};

struct Sample {
    long long timestamp = 0;
    double xIn = 0.0;
    double yIn = 0.0;
    double headingRad = 0.0;
    bool hasMotorData = false;
    std::array<MotorCommand, motorCount> motorCommands{};
    std::array<double, motorCount> motorActualVelocity{};
};

std::vector<std::string> split(const std::string &line) {
    std::vector<std::string> fields;
    std::stringstream stream(line);
    std::string field;
    while (std::getline(stream, field, ',')) fields.push_back(field);
    return fields;
}

std::string trim(const std::string &value) {
    const std::size_t first = value.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) return "";
    const std::size_t last = value.find_last_not_of(" \t\r\n");
    return value.substr(first, last - first + 1);
}

bool parseNumber(const std::string &field, double &value) {
    try {
        std::size_t parsedLength = 0;
        value = std::stod(field, &parsedLength);
        return parsedLength == field.size() && std::isfinite(value);
    } catch (const std::exception &) {
        return false;
    }
}

bool parseSample(const std::string &line, Sample &sample) {
    std::vector<std::string> fields = split(line);
    for (std::string &field : fields) field = trim(field);
    if (fields.size() != 4 && fields.size() < motorRecordingFieldCount) return false;

    try {
        std::size_t parsedLength = 0;
        sample.timestamp = std::stoll(fields[0], &parsedLength);
        if (parsedLength != fields[0].size() || sample.timestamp < 0 ||
            sample.timestamp > 2147483647LL) {
            return false;
        }
    } catch (const std::exception &) {
        return false;
    }

    if (!parseNumber(fields[1], sample.xIn) ||
        !parseNumber(fields[2], sample.yIn) ||
        !parseNumber(fields[3], sample.headingRad)) {
        return false;
    }

    sample.hasMotorData = fields.size() >= motorRecordingFieldCount;
    if (sample.hasMotorData) {
        for (std::size_t motor = 0; motor < motorCount; ++motor) {
            double position = 0.0;
            double velocity = 0.0;
            double voltage = 0.0;
            double commandMode = 0.0;
            double commandValue = 0.0;
            double commandVelocity = 0.0;
            const std::size_t field = 4 + motor * telemetryFieldsPerMotor;
            if (!parseNumber(fields[field], position) ||
                !parseNumber(fields[field + 1], velocity) ||
                !parseNumber(fields[field + 2], voltage) ||
                std::trunc(voltage) != voltage || voltage < -12000.0 ||
                voltage > 12000.0 ||
                !parseNumber(fields[field + 3], commandMode) ||
                !parseNumber(fields[field + 4], commandValue) ||
                !parseNumber(fields[field + 5], commandVelocity) ||
                std::trunc(commandMode) != commandMode || commandMode < 0.0 ||
                commandMode > 2.0 || std::trunc(commandVelocity) != commandVelocity ||
                commandVelocity < 0.0 || commandVelocity > 600.0 ||
                (commandMode == 1.0 &&
                 (std::trunc(commandValue) != commandValue ||
                  commandValue < -255.0 || commandValue > 255.0)) ||
                (commandMode == 0.0 && commandValue != 0.0) ||
                (commandMode == 2.0 && commandVelocity == 0.0)) {
                return false;
            }
            sample.motorCommands[motor] = {
                static_cast<int>(commandMode), commandValue,
                static_cast<int>(commandVelocity)
            };
            sample.motorActualVelocity[motor] = velocity;
        }
    }
    return true;
}

double distanceBetween(const Sample &a, const Sample &b) {
    return std::hypot(b.xIn - a.xIn, b.yIn - a.yIn);
}

double headingChangeBetween(const Sample &a, const Sample &b) {
    double change = b.headingRad - a.headingRad;
    while (change > pi) change -= 2.0 * pi;
    while (change < -pi) change += 2.0 * pi;
    return std::abs(change);
}

bool convert(const std::string &inputPath, const std::string &outputPath) {
    std::ifstream input(inputPath);
    if (!input) {
        std::cerr << "Could not open input file: " << inputPath << '\n';
        return false;
    }
    std::ofstream output(outputPath);
    if (!output) {
        std::cerr << "Could not open output file: " << outputPath << '\n';
        return false;
    }

    std::string line;
    std::getline(input, line); // CSV header
    std::vector<Sample> samples;
    std::array<double, motorCount> lastSafeMotorVelocity{};
    while (std::getline(input, line)) {
        Sample sample;
        if (!parseSample(line, sample)) continue;
        if (!samples.empty() &&
            sample.timestamp < samples.back().timestamp) {
            std::cerr << "Recording timestamps must be nondecreasing.\n";
            return false;
        }
        if (!samples.empty() && sample.hasMotorData != samples.front().hasMotorData) {
            std::cerr << "The input mixes pose-only and motor recordings.\n";
            return false;
        }
        if (sample.hasMotorData) {
            for (std::size_t motor = 0; motor < motorCount; ++motor) {
                if (sample.motorCommands[motor].mode != 1) {
                    lastSafeMotorVelocity[motor] = 0.0;
                    sample.motorActualVelocity[motor] = 0.0;
                    continue;
                }

                const double actualVelocity = sample.motorActualVelocity[motor];
                if (std::abs(actualVelocity) > motorMaxRpm[motor] * rpmOutlierTolerance) {
                    sample.motorActualVelocity[motor] = lastSafeMotorVelocity[motor];
                } else {
                    sample.motorActualVelocity[motor] = std::clamp(
                        actualVelocity, -motorMaxRpm[motor], motorMaxRpm[motor]);
                    lastSafeMotorVelocity[motor] = sample.motorActualVelocity[motor];
                }
            }
        }
        samples.push_back(sample);
    }
    if (samples.empty()) {
        std::cerr << "The input contains no valid odometry samples.\n";
        return false;
    }

    if (samples.front().hasMotorData) {
        output << "#include \"main.h\"\n"
               << "#include \"recorder.hpp\"\n\n"
               << "namespace auton {\n\n"
               << "void recorded_routine() {\n"
               << "    isAuton = true;\n"
               << "    const char *recorded_samples = R\"REC(\n";
        output << std::fixed << std::setprecision(4);
        for (const Sample &sample : samples) {
            output << "        " << sample.timestamp << ','
                   << sample.xIn << ',' << sample.yIn << ','
                   << std::setprecision(6) << sample.headingRad
                   << std::setprecision(4);
            for (std::size_t motor = 0; motor < motorCount; ++motor) {
                const MotorCommand &command = sample.motorCommands[motor];
                output << ',' << command.mode << ','
                       << std::fixed << std::setprecision(4) << command.value
                       << ',' << command.velocity << ','
                       << std::setprecision(2)
                       << sample.motorActualVelocity[motor];
                output << std::setprecision(4);
            }
            output << '\n';
        }
        output << "    )REC\";\n"
               << "    recorder::replay_commands(recorded_samples);\n"
               << "    isAuton = false;\n"
               << "}\n\n"
               << "} // namespace auton\n";

        std::cout << "Converted " << samples.size()
                  << " timestamped IMU and all-motor command samples to "
                  << outputPath << '\n';
        return true;
    }

    std::vector<Sample> filtered;
    filtered.push_back(samples.front());
    for (std::size_t i = 1; i < samples.size(); ++i) {
        const Sample &candidate = samples[i];
        const Sample &last = filtered.back();
        if (distanceBetween(last, candidate) >= minTravelDistanceInches ||
            headingChangeBetween(last, candidate) >= minHeadingChangeRadians) {
            filtered.push_back(candidate);
        }
    }

    output << "#include \"main.h\"\n"
           << "#include \"odom.hpp\"\n\n"
           << "namespace auton {\n\n"
           << "void recorded_routine() {\n"
           << "    isAuton = true;\n";

    if (filtered.size() >= 2) {
        const long long playbackTimeoutMs =
            std::max(15000LL, samples.back().timestamp + 5000LL);
        output << "    const char *recorded_path = R\"(\n";
        output << std::fixed << std::setprecision(2);
        for (const Sample &sample : filtered) {
            output << "        " << sample.xIn << " " << sample.yIn << "\n";
        }
        output << ")\";\n";
        output << "    robot.follow(recorded_path, " << playbackTimeoutMs << ".0);\n";
    } else {
        output << std::fixed << std::setprecision(6);
        output << "    odomSetPose(" << filtered.front().xIn << ", "
               << filtered.front().yIn << ", " << filtered.front().headingRad << ");\n";
    }

    output << "    isAuton = false;\n"
           << "}\n\n"
           << "} // namespace auton\n";

    std::cout << "Converted " << filtered.size() << " filtered odometry points to "
              << outputPath << '\n';
    return true;
}

} // namespace

int main(int argc, char **argv) {
    if (argc != 3) {
        std::cerr << "Usage: cppconvertapp <recording.csv> <recorded_auton.cpp>\n";
        return 2;
    }
    return convert(argv[1], argv[2]) ? 0 : 1;
}
