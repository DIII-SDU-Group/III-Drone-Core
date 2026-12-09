#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <string>

#include <unistd.h>

#include <iii_drone_core/utils/opti_track_calibration_file.hpp>

using namespace iii_drone::utils::opti_track_calibration_file;

namespace {

// As the Runtime API writes it (iii_drone_runtime.opti_track_calibration_file).
std::string calibrationText(int rigid_body_id, double yaw_deg = 88.47) {
    return "# OptiTrack body-alignment calibration of the pose relay.\n"
        "schema: \"iii.opti-track-calibration/v1\"\n"
        "rigid_body_id: " + std::to_string(rigid_body_id) + "\n"
        "body_alignment_roll_deg: 1.1\n"
        "body_alignment_pitch_deg: -0.2\n"
        "body_alignment_yaw_deg: " + std::to_string(yaw_deg) + "\n"
        "calibrated_at: \"2026-12-07T10:11:12+00:00\"\n"
        "source: \"calibration\"\n"
        "session_id: \"calibration-3-1765100000\"\n"
        "residual_deg: 1.4\n"
        "uncertainty_deg: 0.26\n"
        "delay_ms: 10.0\n";
}

class CalibrationDirectory : public ::testing::Test {
protected:
    void SetUp() override {
        directory_ = std::filesystem::temp_directory_path() /
            ("opti_track_calibration_" + std::to_string(::getpid()) + "_" +
             ::testing::UnitTest::GetInstance()->current_test_info()->name());
        std::filesystem::remove_all(directory_);
        std::filesystem::create_directories(directory_);
        path_ = (directory_ / "calibration.yaml").string();
    }

    void TearDown() override {
        std::filesystem::remove_all(directory_);
    }

    void write(const std::string & path, const std::string & text) {
        std::ofstream(path, std::ios::binary) << text;
    }

    std::filesystem::path directory_;
    std::string path_;
};

}  // namespace

TEST(CalibrationFile, ParsesTheFileTheRuntimeApiWrites) {
    std::string error;
    const auto calibration = ParseCalibration(calibrationText(10), error);
    ASSERT_TRUE(calibration.has_value()) << error;
    EXPECT_EQ(calibration->rigid_body_id, 10);
    EXPECT_DOUBLE_EQ(calibration->alignment.roll_deg, 1.1);
    EXPECT_DOUBLE_EQ(calibration->alignment.pitch_deg, -0.2);
    EXPECT_DOUBLE_EQ(calibration->alignment.yaw_deg, 88.47);
    EXPECT_EQ(calibration->calibrated_at, "2026-12-07T10:11:12+00:00");
    EXPECT_EQ(calibration->source, "calibration");
}

TEST(CalibrationFile, AcceptsPlainAndSingleQuotedScalars) {
    std::string error;
    const auto calibration = ParseCalibration(
        "schema: iii.opti-track-calibration/v1\n"
        "rigid_body_id: 0\n"
        "body_alignment_roll_deg: -180\n"
        "body_alignment_pitch_deg: 90.0  # limit\n"
        "body_alignment_yaw_deg: 180.0\n"
        "source: 'it''s imported'\n",
        error);
    ASSERT_TRUE(calibration.has_value()) << error;
    EXPECT_EQ(calibration->rigid_body_id, 0);
    EXPECT_DOUBLE_EQ(calibration->alignment.pitch_deg, 90.0);
    EXPECT_EQ(calibration->source, "it's imported");
}

TEST(CalibrationFile, RejectsEveryInvalidFile) {
    const std::string valid = calibrationText(10);
    const auto replaced = [&valid](const std::string & from, const std::string & to) {
        std::string text = valid;
        text.replace(text.find(from), from.size(), to);
        return text;
    };
    const std::vector<std::pair<std::string, std::string>> cases{
        {"", "no schema"},
        {"garbage\n", "is not 'key: value'"},
        {replaced("schema: \"iii.opti-track-calibration/v1\"", "schema: other/v2"), "schema is other/v2"},
        {replaced("rigid_body_id: 10", "rigid_body_id: -1"), "rigid_body_id must be an integer >= 0"},
        {replaced("rigid_body_id: 10", "rigid_body_id: 1.5"), "rigid_body_id must be an integer >= 0"},
        {replaced("body_alignment_yaw_deg: 88.470000", "body_alignment_yaw_deg: nan"),
         "body_alignment_yaw_deg must be a finite number"},
        {replaced("body_alignment_pitch_deg: -0.2", "body_alignment_pitch_deg: 91"),
         "body_alignment_pitch_deg must be in [-90, 90] deg"},
        {replaced("body_alignment_roll_deg: 1.1\n", ""), "body_alignment_roll_deg must be a finite number"},
        {valid + "rigid_body_id: 11\n", "rigid_body_id is given twice"},
        {replaced("rigid_body_id: 10", "rigid_body:\n  id: 10"), "is indented"},
        {replaced("source: \"calibration\"", "source: \"calibration"), "unterminated string"},
        {replaced("rigid_body_id: 10", "rigid_body_id: [10]"), "not a plain scalar"},
    };
    for (const auto & [text, expected] : cases) {
        std::string error;
        EXPECT_FALSE(ParseCalibration(text, error).has_value()) << expected;
        EXPECT_NE(error.find(expected), std::string::npos) << "expected '" << expected << "', got '" << error << "'";
    }
}

TEST_F(CalibrationDirectory, NoFileIsNotCalibrated) {
    const auto load = LoadCalibration(path_, 10);
    EXPECT_FALSE(load.calibrated);
    EXPECT_NE(load.reason.find("no calibration file at " + path_), std::string::npos) << load.reason;
    EXPECT_NE(load.reason.find("iii opti-track calibrate"), std::string::npos) << load.reason;
}

TEST_F(CalibrationDirectory, AValidFileOfTheRigidBodyIsCalibrated) {
    write(path_, calibrationText(10));
    const auto load = LoadCalibration(path_, 10);
    ASSERT_TRUE(load.calibrated) << load.reason;
    EXPECT_FALSE(load.from_backup);
    EXPECT_TRUE(load.reason.empty());
    EXPECT_DOUBLE_EQ(load.calibration.alignment.yaw_deg, 88.47);
}

TEST_F(CalibrationDirectory, AnotherRigidBodysCalibrationIsNotUsed) {
    write(path_, calibrationText(7));
    write(path_ + ".bak", calibrationText(10));
    const auto load = LoadCalibration(path_, 10);
    EXPECT_FALSE(load.calibrated);
    EXPECT_NE(load.reason.find("is for rigid body 7, the relay is configured for rigid body 10"), std::string::npos)
        << load.reason;
}

TEST_F(CalibrationDirectory, ACorruptFileFallsBackToAValidBackup) {
    write(path_, "schema: \"iii.opti-track-calib");  // a torn write
    write(path_ + ".bak", calibrationText(10, 87.0));
    const auto load = LoadCalibration(path_, 10);
    ASSERT_TRUE(load.calibrated) << load.reason;
    EXPECT_TRUE(load.from_backup);
    EXPECT_DOUBLE_EQ(load.calibration.alignment.yaw_deg, 87.0);
    EXPECT_NE(load.reason.find("using the previous calibration in " + path_ + ".bak"), std::string::npos)
        << load.reason;
}

TEST_F(CalibrationDirectory, ACorruptFileWithoutAUsableBackupIsNotCalibrated) {
    write(path_, "not: a calibration\n");
    auto load = LoadCalibration(path_, 10);
    EXPECT_FALSE(load.calibrated);
    EXPECT_NE(load.reason.find("calibration file " + path_ + " is invalid: no schema"), std::string::npos)
        << load.reason;

    write(path_ + ".bak", calibrationText(7));
    load = LoadCalibration(path_, 10);
    EXPECT_FALSE(load.calibrated);
    EXPECT_NE(load.reason.find("the backup " + path_ + ".bak is for rigid body 7"), std::string::npos) << load.reason;

    write(path_ + ".bak", "garbage");
    load = LoadCalibration(path_, 10);
    EXPECT_FALSE(load.calibrated);
    EXPECT_NE(load.reason.find("is unusable too"), std::string::npos) << load.reason;
}

TEST_F(CalibrationDirectory, ARemovedFileIsNotReplacedByItsBackup) {
    // Removing the file is how an operator withdraws a calibration.
    write(path_ + ".bak", calibrationText(10));
    const auto load = LoadCalibration(path_, 10);
    EXPECT_FALSE(load.calibrated);
    EXPECT_NE(load.reason.find("no calibration file"), std::string::npos) << load.reason;
}

TEST_F(CalibrationDirectory, ADirectoryOrAnOversizedFileIsUnreadable) {
    std::filesystem::create_directories(path_);
    auto load = LoadCalibration(path_, 10);
    EXPECT_FALSE(load.calibrated);
    EXPECT_NE(load.reason.find("is not a readable regular file"), std::string::npos) << load.reason;
    std::filesystem::remove_all(path_);

    write(path_, calibrationText(10) + "# " + std::string(kMaxCalibrationFileBytes, 'x') + "\n");
    load = LoadCalibration(path_, 10);
    EXPECT_FALSE(load.calibrated);
    EXPECT_NE(load.reason.find("is larger than"), std::string::npos) << load.reason;
}
