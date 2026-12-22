#include "balance_assist_controller/balance_controller.hpp"

#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <unistd.h>

namespace
{
void require(bool value, const char* message)
{
  if (!value) throw std::runtime_error(message);
}
struct TempFile
{
  std::filesystem::path directory;
  std::filesystem::path file;
  TempFile()
  {
    char pattern[] = "/tmp/balance_config_test_XXXXXX";
    const auto path = mkdtemp(pattern);
    if (!path) throw std::runtime_error("mkdtemp failed");
    directory = path;
    file = directory / "controller.yaml";
  }
  ~TempFile() { std::filesystem::remove_all(directory); }
  void write(const std::string& contents) const { std::ofstream(file) << contents; }
};
}  // namespace

int main(int argc, char** argv)
{
  try {
    require(argc == 2, "expected real configuration path");
    // Only construct the value-type configuration. No ROS node, executor or CAN.
    balance_assist_controller::ControlConfig config;
    config.load_from_file(argv[1]);
    TempFile temp;
    temp.write("TILT_FULL_CTRL_MODE: MPC_ROLL_DECOUPLED\n"
               "DRIVE_MOTOR_CONTROL_MODE: rear_only\nREAR_MOTOR_ENABLED: true\n"
               "TARGET_THETA: -0.0174\nMPC_ROLL_DECOUPLED: {R: 2.0}\n");
    config.load_from_file(temp.file.string());
    require(config.MPC_ROLL_DECOUPLED.r == 2.0, "valid block not applied");
    const auto saved = config;
    const auto reject = [&](const std::string& yaml) {
      temp.write(yaml);
      bool rejected = false;
      try { config.load_from_file(temp.file.string()); }
      catch (const std::exception&) { rejected = true; }
      require(rejected, "invalid YAML was reported as successfully loaded");
      require(config.MPC_ROLL_DECOUPLED.r == saved.MPC_ROLL_DECOUPLED.r &&
          config.TARGET_THETA == saved.TARGET_THETA && config.SPEED_KP == saved.SPEED_KP &&
          config.MODEL_I_XX == saved.MODEL_I_XX &&
          config.DRIVE_MOTOR_CONTROL_MODE == saved.DRIVE_MOTOR_CONTROL_MODE &&
          config.TILT_FULL_CTRL_MODE == saved.TILT_FULL_CTRL_MODE,
          "invalid YAML partially changed the live configuration");
    };
    reject("MPC_ROLL_DECOUPLED: {R: 3.0}\nTARGET_THETA: [bad]\n");
    reject("MPC_ROLL_DECOUPLED: {R: 3.0}\nSPEED_KP: [bad]\n");
    reject("MPC_ROLL_DECOUPLED: {N: 0}\n");
    reject("MPC_ROLL_DECOUPLED: {RD: 0.0001}\n");
    reject("MPC_ROLL_DECOUPLED: {R: 3.0}\nMODEL_I_XX: -1\n");
    reject("MPC_ROLL_DECOUPLED: {R: 3.0}\nMAX_STEER: bad\n");
    reject("MPC_ROLL_DECOUPLED: {R: 3.0}\nWHEEL_RADIUS: 0\n");
    reject("MPC_ROLL_DECOUPLED: {R: 3.0}\nSPEED_KP: .nan\n");
    reject("MPC_ROLL_DECOUPLED: {R: 3.0}\nTARGET_THETA: 10\n");
    reject("MPC_ROLL_DECOUPLED: {R: 3.0}\nDRIVE_MOTOR_CONTROL_MODE: front_only\n");
    reject("MPC_ROLL_DECOUPLED: {QTHETA: 1}\n");
    reject("");
    reject("[not, a, mapping]");
    reject("MPC_ROLL_DECOUPLED: [");
    bool missing_rejected = false;
    try { config.load_from_file((temp.directory / "missing.yaml").string()); }
    catch (const std::exception&) { missing_rejected = true; }
    require(missing_rejected, "missing file was accepted");
    temp.write("MPC_ROLL_DECOUPLED: {R: 4.0}\n");
    config.load_from_file(temp.file.string());
    require(config.MPC_ROLL_DECOUPLED.r == 4.0 &&
        config.TARGET_THETA == saved.TARGET_THETA && config.SPEED_KP == saved.SPEED_KP &&
        config.TILT_FULL_CTRL_MODE == saved.TILT_FULL_CTRL_MODE,
        "valid partial reload did not preserve unspecified settings");
    std::cout << "PASS real YAML, atomic rejection, physical model validation, partial update\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
