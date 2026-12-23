#include <gtest/gtest.h>
#include <octomap/OcTree.h>
#include <sys/wait.h>

#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace {

namespace fs = std::filesystem;

struct RunResult {
  int exit_code;
  std::string output;
};

RunResult RunCommand(const std::string& cmd) {
  std::array<char, 256> buf{};
  std::string out;
  FILE* pipe = popen(cmd.c_str(), "r");
  if (!pipe) {
    return {-1, ""};
  }
  while (fgets(buf.data(), static_cast<int>(buf.size()), pipe) != nullptr) {
    out += buf.data();
  }
  int status = pclose(pipe);
  int code = WIFEXITED(status) ? WEXITSTATUS(status) : -1;
  return {code, out};
}

class ReadTreeTest : public ::testing::Test {
 protected:
  void SetUp() override {
    tmp_dir_ = fs::temp_directory_path() / "sky_sentinel_read_tree_test";
    fs::remove_all(tmp_dir_);
    fs::create_directories(tmp_dir_);
  }

  void TearDown() override {
    fs::remove_all(tmp_dir_);
  }

  std::string Bin() const {
    return std::string("\"") + READ_TREE_BIN + "\"";
  }

  fs::path tmp_dir_;
};

TEST_F(ReadTreeTest, RejectsInvalidArgCount) {
  auto res = RunCommand(Bin() + " >/dev/null 2>&1");
  EXPECT_EQ(res.exit_code, 2);
}

TEST_F(ReadTreeTest, RejectsMissingTreeFile) {
  auto missing = tmp_dir_ / "missing.bt";
  auto out = tmp_dir_ / "out.bin";
  auto res = RunCommand(Bin() + " \"" + missing.string() + "\" \"" + out.string() + "\"");
  EXPECT_EQ(res.exit_code, 3);
}

TEST_F(ReadTreeTest, RejectsEmptyTree) {
  auto bt = tmp_dir_ / "empty.bt";
  auto out = tmp_dir_ / "out.bin";
  octomap::OcTree tree(0.1);
  ASSERT_TRUE(tree.writeBinary(bt.string()));
  auto res = RunCommand(Bin() + " \"" + bt.string() + "\" \"" + out.string() + "\"");
  EXPECT_EQ(res.exit_code, 3);
}

TEST_F(ReadTreeTest, RejectsOutOfRangeResolution) {
  for (double bad_res : {0.02, 1.0}) {
    auto bt = tmp_dir_ / ("bad_" + std::to_string(bad_res) + ".bt");
    auto out = tmp_dir_ / "out.bin";
    octomap::OcTree tree(bad_res);
    tree.updateNode(octomap::point3d(0.0f, 0.0f, 0.0f), true);
    tree.updateNode(octomap::point3d(static_cast<float>(bad_res * 2.0), 0.0f, 0.0f), false);
    ASSERT_TRUE(tree.writeBinary(bt.string()));
    auto res = RunCommand(Bin() + " \"" + bt.string() + "\" \"" + out.string() + "\"");
    EXPECT_EQ(res.exit_code, 4) << "res=" << bad_res;
  }
}

TEST_F(ReadTreeTest, DumpsValidTreeInZYXOrder) {
  const double r = 0.2;
  auto bt = tmp_dir_ / "valid.bt";
  auto out = tmp_dir_ / "out.bin";

  octomap::OcTree tree(r);
  // Two distinct voxel states on the same X axis to ensure size > 1 and known dims.
  const octomap::point3d occ_pt(0.1f, 0.1f, 0.1f);
  const octomap::point3d free_pt(0.5f, 0.1f, 0.1f);
  tree.updateNode(occ_pt, true);
  tree.updateNode(free_pt, false);
  ASSERT_TRUE(tree.writeBinary(bt.string()));

  auto res = RunCommand(Bin() + " \"" + bt.string() + "\" \"" + out.string() + "\"");
  ASSERT_EQ(res.exit_code, 0) << res.output;

  int lo[3]{}, n[3]{};
  double out_r = 0.0;
  std::istringstream iss(res.output);
  ASSERT_TRUE(iss >> lo[0] >> lo[1] >> lo[2] >> n[0] >> n[1] >> n[2] >> out_r);
  EXPECT_NEAR(out_r, r, 1e-9);
  ASSERT_EQ(n[1], 1);
  ASSERT_EQ(n[2], 1);
  ASSERT_GE(n[0], 3);

  std::ifstream ifs(out, std::ios::binary);
  ASSERT_TRUE(ifs.is_open());
  std::vector<char> bytes((std::istreambuf_iterator<char>(ifs)),
                          std::istreambuf_iterator<char>());
  ASSERT_EQ(bytes.size(), static_cast<size_t>(n[0] * n[1] * n[2]));

  // Occupied at x=0 (0.1), absent at x=1 (0.3), known free at x=2 (0.5).
  EXPECT_EQ(bytes[0], 2);
  EXPECT_EQ(bytes[1], 0);
  EXPECT_EQ(bytes[2], 1);
}

}  // namespace
