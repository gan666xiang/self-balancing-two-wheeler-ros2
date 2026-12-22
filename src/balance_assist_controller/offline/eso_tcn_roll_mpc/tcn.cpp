#include "tcn.hpp"
#include "m4_weights.hpp"
#include <Eigen/Dense>
#include <algorithm>
#include <chrono>
#include <cmath>

namespace eso_tcn_roll {
namespace {
using Eigen::MatrixXf;
using Eigen::VectorXf;
using Clock = std::chrono::steady_clock;
using RowMatrix = Eigen::Matrix<float,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;
using Weights = Eigen::Map<const RowMatrix>;
using Bias = Eigen::Map<const VectorXf>;
using namespace frozen_m4;

float silu(float x) { return x / (1.f + std::exp(-x)); }

MatrixXf project(const MatrixXf& input, int channels, const float* weights, const float* bias) {
  MatrixXf result = Weights(weights,channels,input.rows()) * input;
  result.colwise() += Bias(bias,channels);
  return result;
}

struct Block { const float* weight; const float* bias; int dilation; };
const Block encoder[] = {
  {blocks_0_conv_weight,blocks_0_conv_bias,1}, {blocks_1_conv_weight,blocks_1_conv_bias,2},
  {blocks_2_conv_weight,blocks_2_conv_bias,4}, {blocks_3_conv_weight,blocks_3_conv_bias,8},
  {blocks_4_conv_weight,blocks_4_conv_bias,16}};
const Block decoder[] = {
  {decoder_blocks_0_conv_weight,decoder_blocks_0_conv_bias,1},
  {decoder_blocks_1_conv_weight,decoder_blocks_1_conv_bias,2},
  {decoder_blocks_2_conv_weight,decoder_blocks_2_conv_bias,4},
  {decoder_blocks_3_conv_weight,decoder_blocks_3_conv_bias,8}};

void residual(MatrixXf& x, const Block& block) {
  const int channels = x.rows();
  MatrixXf y = Bias(block.bias,channels).replicate(1,x.cols());
  for (int tap=0; tap<3; ++tap) {
    const int width = x.cols() - (2-tap)*block.dilation;
    if (width > 0)
      y.rightCols(width).noalias() += Weights(block.weight+tap*channels*channels,channels,channels) * x.leftCols(width);
  }
  x += y.unaryExpr(&silu);
}

Eigen::RowVectorXf infer(const std::deque<TimedTcnFeature>& history) {
  MatrixXf h(10,32);
  for (int t=0;t<32;++t) h.col(t) = Bias(history[t].normalized.data(),10);
  MatrixXf x = project(h,32,projection_weight,projection_bias);
  for (const auto& b : encoder) residual(x,b);
  MatrixXf latent = project(x.rightCols(1),16,latent_weight,latent_bias).unaryExpr(&silu);
  MatrixXf z = project(latent,24,decoder_input_weight,decoder_input_bias).replicate(1,15);
  for (const auto& b : decoder) residual(z,b);
  return project(z,1,correction_weight,correction_bias) * dscale[0];
}
}

void TcnHistory::reset() {
  last_query_ns_ = 0;
  samples_.clear();
  history_.clear();
}

TcnResult TcnHistory::push(const TcnInput& meta, const std::array<double,7>& state,
                           double theta_part, double steer_gain, double eso) {
  TcnResult result;
  auto fail = [&](const char* status) {
    reset();
    result.status = status;
    return result;
  };
  constexpr std::int64_t freshness_ns = 20000000;
  constexpr std::int64_t stream_timeout_ns = 100000000;  // Same as the online input timeout.
  // At 100 Hz a feature spans four IMU intervals and inference uses 32 features.
  // Limit the age of each window independently when live ticks skip a sample.
  // Six nominal 10 ms periods, with half a period of tolerance for jitter.
  constexpr std::int64_t residual_span_ns = 65000000;
  constexpr std::int64_t history_span_ns = 480000000;
  if (meta.imu_ns < 0 || meta.query_ns < meta.imu_ns)
    return fail("stale_imu");

  const char* warming = "warmup";
  if (meta.live_timer) {
    if (!samples_.empty() && (meta.query_ns <= last_query_ns_ ||
        meta.imu_ns < samples_.back().imu_ns ||
        meta.query_ns - samples_.back().imu_ns > stream_timeout_ns)) {
      reset();
      warming = "source_discontinuity";
    }
    last_query_ns_ = meta.query_ns;
    if (meta.query_ns - meta.imu_ns > freshness_ns) {
      result.status = "stale_imu";
      return result;
    }
    while (!history_.empty() && meta.imu_ns - history_.front().imu_ns > history_span_ns)
      history_.pop_front();
    if (!samples_.empty() && meta.imu_ns == samples_.back().imu_ns) {
      result.count = history_.size();
      if (history_.size() == 32 && meta.query_ns - history_.back().imu_ns <= freshness_ns)
        result.status = history_.back().imu_ns == meta.imu_ns ? "held_imu" : "held_correction";
      else
        result.status = "warmup";
      return result;
    }
  } else {
    if (meta.query_ns - meta.imu_ns > freshness_ns) return fail("stale_imu");
    if (!samples_.empty() && (meta.query_ns - last_query_ns_ != 10000000 ||
        meta.imu_ns <= samples_.back().imu_ns ||
        meta.imu_ns - samples_.back().imu_ns > freshness_ns)) {
      reset();
      warming = "source_discontinuity";
    }
    last_query_ns_ = meta.query_ns;
  }
  samples_.push_back({meta.query_ns,meta.imu_ns,state[1],state[6],theta_part,steer_gain});
  if (samples_.size()>5) samples_.pop_front();
  result.status = warming;
  if (samples_.size()<5) return result;
  if (meta.live_timer && meta.imu_ns - samples_.front().imu_ns > residual_span_ns) {
    // Skip this residual until four recent intervals are available.
    result.status = history_.size() == 32 && meta.query_ns - history_.back().imu_ns <= freshness_ns
                        ? "held_correction" : "residual_gap";
    return result;
  }
  double integral = 0;
  for (int i=0;i<4;++i) {
    const auto& left = samples_[i];
    const auto& right = samples_[i+1];
    integral += (right.imu_ns-left.imu_ns)*1e-9*(left.theta_part+left.steer_gain*right.command);
  }
  const double span = (meta.imu_ns-samples_.front().imu_ns)*1e-9;
  std::copy(state.begin(),state.end(),result.feature.begin());
  result.feature[7] = (state[1]-samples_.front().p-integral)/span;
  result.feature[8] = (meta.query_ns-meta.imu_ns)*1e-9;
  result.feature[9] = eso;
  for (int i=0;i<10;++i) {
    result.normalized[i] = (result.feature[i]-frozen_m4::hm[i])/frozen_m4::hs[i];
    if (!std::isfinite(result.normalized[i])) return fail("nonfinite_feature");
  }
  history_.push_back({meta.imu_ns, result.normalized});
  if (history_.size()>32) history_.pop_front();
  result.count = history_.size();
  if (result.count<32) return result;
  const auto start = Clock::now();
  const auto correction = infer(history_);
  result.inference_ms = std::chrono::duration<double,std::milli>(Clock::now()-start).count();
  if (!correction.allFinite()) return fail("nonfinite_output");
  for (int j=0;j<15;++j) {
    result.correction[j] = correction[j];
    result.total[j] = static_cast<float>(eso) + correction[j];
  }
  result.status = "ready";
  return result;
}
}
