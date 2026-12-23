#include "particle_filter.h"

#include <math.h>

namespace {
const double PI = 3.1415926535897932384626433832795;

double degToRad(double degrees) {
  return degrees * PI / 180.0;
}

double radToDeg(double radians) {
  return radians * 180.0 / PI;
}

double square(double value) {
  return value * value;
}
}

ParticleFilter* ParticleFilter::active_filter_ = 0;

ParticleFilterConfig ParticleFilter::defaultConfig() {
  ParticleFilterConfig config;

  config.field_width = 144.0;
  config.field_height = 144.0;
  config.field_origin_x = 0.0;
  config.field_origin_y = 0.0;

  config.tracking_wheel = 0;
  config.tracking_wheel_diameter = 2.75;
  config.tracking_wheel_offset = -2.0;
  config.tracking_wheel_direction = 1;
  config.tracking_wheel_distance_scale = 1.0;

  config.inertial_sensor = 0;
  config.heading_offset_deg = 0.0;
  config.heading_direction = 1;

  config.distance1.sensor = 0;
  config.distance1.mount_x = 0.0; // measure from the center of the robot to the sensor right is positive
  config.distance1.mount_y = 0.25; // measure from the center of the robot to the sensor forward is positive
  config.distance1.mount_angle_deg = 0.0;
  config.distance1.measurement_sigma = 2.0;
  config.distance1.min_valid_inches = 2.0;
  config.distance1.max_valid_inches = 70.0;

  config.distance2.sensor = 0;
  config.distance2.mount_x = 0.0; //refer to line 42 and 43 for mount_x and mount_y
  config.distance2.mount_y = 0.0;
  config.distance2.mount_angle_deg = 180.0;
  config.distance2.measurement_sigma = 2.0;
  config.distance2.min_valid_inches = 2.0;
  config.distance2.max_valid_inches = 70.0;

  config.particle_count = 160;
  config.update_interval_ms = 20;
  config.resampling_threshold = 0.5;

  config.initial_x_std = 6.0;
  config.initial_y_std = 6.0;
  config.initial_heading_std_deg = 5.0;
  config.wheel_noise_per_inch = 0.025;
  config.wheel_noise_at_rest = 0.02;
  config.lateral_noise_per_inch = 0.035;
  config.lateral_noise_at_rest = 0.03;
  config.heading_noise_per_deg = 0.002;
  config.heading_noise_at_rest_deg = 0.15;

  config.wheel_reset_jump_inches = 12.0;
  config.outlier_probability = 0.05;
  config.resample_position_jitter = 0.03;
  config.resample_heading_jitter_deg = 0.10;

  return config;
}

ParticleFilter::ParticleFilter(const ParticleFilterConfig& config)
  : config_(config),
    initialized_(false),
    running_(false),
    tracking_wheel_baseline_(0.0),
    previous_heading_deg_(0.0),
    effective_sample_size_(0.0),
    random_state_(0xA341316C) {
  pose_.x = config_.field_origin_x;
  pose_.y = config_.field_origin_y;
  pose_.heading = 0.0;
  uncertainty_.x_std = 0.0;
  uncertainty_.y_std = 0.0;
  uncertainty_.heading_std = 0.0;
  uncertainty_.effective_sample_ratio = 0.0;

  if (config_.particle_count < 1) {
    config_.particle_count = 1;
  }
  if (config_.particle_count > MAX_PARTICLES) {
    config_.particle_count = MAX_PARTICLES;
  }
  if (config_.update_interval_ms < 5) {
    config_.update_interval_ms = 5;
  }
  if (config_.resampling_threshold < 0.0) {
    config_.resampling_threshold = 0.0;
  } else if (config_.resampling_threshold > 1.0) {
    config_.resampling_threshold = 1.0;
  }
  if (config_.tracking_wheel_direction == 0) {
    config_.tracking_wheel_direction = 1;
  }
  if (config_.heading_direction == 0) {
    config_.heading_direction = 1;
  }
}

double ParticleFilter::randomUnit() {
  random_state_ ^= random_state_ << 13;
  random_state_ ^= random_state_ >> 17;
  random_state_ ^= random_state_ << 5;
  return (random_state_ + 1u) * (1.0 / 4294967297.0);
}

double ParticleFilter::randomNormal(double mean, double standard_deviation) {
  if (standard_deviation <= 0.0) {
    return mean;
  }

  double u1 = randomUnit();
  if (u1 < 1e-12) {
    u1 = 1e-12;
  }
  const double u2 = randomUnit();
  const double z = sqrt(-2.0 * log(u1)) * cos(2.0 * PI * u2);
  return mean + z * standard_deviation;
}

double ParticleFilter::wrapAngleRad(double angle) const {
  while (angle > PI) {
    angle -= 2.0 * PI;
  }
  while (angle < -PI) {
    angle += 2.0 * PI;
  }
  return angle;
}

double ParticleFilter::wrapAngleDeg(double angle) const {
  while (angle >= 360.0) {
    angle -= 360.0;
  }
  while (angle < 0.0) {
    angle += 360.0;
  }
  return angle;
}

double ParticleFilter::headingDifferenceRad(double a, double b) const {
  return wrapAngleRad(a - b);
}

void ParticleFilter::setPose(double x, double y, double heading_deg) {
  pose_.x = x;
  pose_.y = y;
  pose_.heading = wrapAngleDeg(heading_deg);
  initialized_ = true;

  initializeParticles();
  estimatePose();

  readTrackingWheel(tracking_wheel_baseline_);
  readInertialHeading(previous_heading_deg_);
}

void ParticleFilter::initializeParticles() {
  const double heading_sigma = degToRad(config_.initial_heading_std_deg);

  for (int i = 0; i < config_.particle_count; ++i) {
    particles_[i].x = randomNormal(pose_.x, config_.initial_x_std);
    particles_[i].y = randomNormal(pose_.y, config_.initial_y_std);
    particles_[i].heading = wrapAngleRad(
      degToRad(pose_.heading) + randomNormal(0.0, heading_sigma));
    particles_[i].log_weight = 1.0 / static_cast<double>(config_.particle_count);
  }
}

void ParticleFilter::reset() {
  stop();
  initialized_ = false;
  effective_sample_size_ = 0.0;
  pose_.x = config_.field_origin_x;
  pose_.y = config_.field_origin_y;
  pose_.heading = 0.0;
  uncertainty_.x_std = 0.0;
  uncertainty_.y_std = 0.0;
  uncertainty_.heading_std = 0.0;
  uncertainty_.effective_sample_ratio = 0.0;
}

int ParticleFilter::taskEntry() {
  while (active_filter_ != 0 && active_filter_->running_) {
    active_filter_->update();
    vex::task::sleep(active_filter_->config_.update_interval_ms);
  }
  return 0;
}

void ParticleFilter::start() {
  if (!initialized_) {
    setPose(config_.field_origin_x, config_.field_origin_y, 0.0);
  }
  running_ = true;
  active_filter_ = this;
  task_handle_ = vex::task(taskEntry);
}

void ParticleFilter::stop() {
  running_ = false;
  active_filter_ = 0;
  task_handle_.stop();
}

bool ParticleFilter::readTrackingWheel(double& wheel_position_inches) {
  wheel_position_inches = 0.0;
  if (config_.tracking_wheel == 0) {
    return false;
  }

  const double degrees = config_.tracking_wheel->position(vex::degrees);
  const double diameter_factor =
    PI * config_.tracking_wheel_diameter / 360.0;
  wheel_position_inches =
    degrees * diameter_factor *
    static_cast<double>(config_.tracking_wheel_direction) *
    config_.tracking_wheel_distance_scale;
  return true;
}

bool ParticleFilter::readInertialHeading(double& heading_deg) {
  heading_deg = 0.0;
  if (config_.inertial_sensor == 0) {
    return false;
  }

  const double raw_deg =
    config_.inertial_sensor->rotation(vex::degrees);
  heading_deg =
    wrapAngleDeg(raw_deg * static_cast<double>(config_.heading_direction) +
                 config_.heading_offset_deg);
  return true;
}

double ParticleFilter::rayWallDistance(double sensor_x, double sensor_y,
                                       double direction_rad) const {
  const double dx = sin(direction_rad);
  const double dy = cos(direction_rad);
  double t = 1e30;

  if (fabs(dx) > 1e-8) {
    const double vertical_x =
      dx > 0.0 ? (config_.field_origin_x + config_.field_width)
               : config_.field_origin_x;
    const double tx = (vertical_x - sensor_x) / dx;
    if (tx >= 0.0) {
      t = tx;
    }
  }
  if (fabs(dy) > 1e-8) {
    const double horizontal_y =
      dy > 0.0 ? (config_.field_origin_y + config_.field_height)
               : config_.field_origin_y;
    const double ty = (horizontal_y - sensor_y) / dy;
    if (ty >= 0.0 && ty < t) {
      t = ty;
    }
  }

  if (t > 1e29) {
    return -1.0;
  }
  return t;
}

double ParticleFilter::sensorLikelihood(
  const DistanceSensorConfig& sensor_config,
  double particle_x, double particle_y,
  double particle_heading) const {
  if (sensor_config.sensor == 0 ||
      !sensor_config.sensor->isObjectDetected()) {
    return 0.0;
  }

  const double measured_mm =
    sensor_config.sensor->objectDistance(vex::distanceUnits::mm);
  if (!std::isfinite(measured_mm) || measured_mm < 0.0) {
    return 0.0;
  }

  const double measured_inches = measured_mm / 25.4;
  if (measured_inches < sensor_config.min_valid_inches ||
      measured_inches > sensor_config.max_valid_inches) {
    return 0.0;
  }

  const double cos_heading = cos(particle_heading);
  const double sin_heading = sin(particle_heading);
  const double sensor_x =
    particle_x + cos_heading * sensor_config.mount_x +
    sin_heading * sensor_config.mount_y;
  const double sensor_y =
    particle_y - sin_heading * sensor_config.mount_x +
    cos_heading * sensor_config.mount_y;

  const double direction =
    particle_heading + degToRad(sensor_config.mount_angle_deg);
  const double expected = rayWallDistance(
    sensor_x, sensor_y, wrapAngleRad(direction));

  if (expected < 0.0 ||
      expected > sensor_config.max_valid_inches ||
      !std::isfinite(expected)) {
    return 0.0;
  }

  const double sigma = sensor_config.measurement_sigma;
  if (sigma <= 0.0) {
    return 0.0;
  }

  const double residual = measured_inches - expected;
  const double gaussian =
    exp(-0.5 * square(residual / sigma)) /
    (sigma * sqrt(2.0 * PI));
  const double field_diagonal =
    sqrt(square(config_.field_width) + square(config_.field_height));
  const double uniform = 1.0 /
    (field_diagonal * field_diagonal);
  const double outlier_probability =
    config_.outlier_probability > 0.0 ? config_.outlier_probability : 0.0;

  const double likelihood =
    (1.0 - outlier_probability) * gaussian +
    outlier_probability * uniform;
  return likelihood > 1e-300 ? likelihood : 1e-300;
}

void ParticleFilter::predict(double wheel_delta_inches,
                             double heading_delta_rad,
                             double heading_midpoint_rad) {
  for (int i = 0; i < config_.particle_count; ++i) {
    const double forward_noise =
      config_.wheel_noise_at_rest +
      config_.wheel_noise_per_inch * fabs(wheel_delta_inches);
    const double forward_delta =
      randomNormal(wheel_delta_inches -
                   config_.tracking_wheel_offset * heading_delta_rad,
                   forward_noise);

    const double lateral_sigma =
      config_.lateral_noise_at_rest +
      config_.lateral_noise_per_inch *
      (fabs(wheel_delta_inches) + fabs(config_.tracking_wheel_offset *
                                       heading_delta_rad));
    const double lateral_delta = randomNormal(0.0, lateral_sigma);

    const double heading_sigma =
      config_.heading_noise_at_rest_deg +
      config_.heading_noise_per_deg *
      fabs(radToDeg(heading_delta_rad));
    const double heading_delta =
      heading_delta_rad +
      degToRad(randomNormal(0.0, heading_sigma));

    const double particle_heading =
      wrapAngleRad(particles_[i].heading + heading_delta);
    const double mid_heading =
      wrapAngleRad(particles_[i].heading + 0.5 * heading_delta);

    const double sin_mid = sin(mid_heading);
    const double cos_mid = cos(mid_heading);

    particles_[i].x +=
      sin_mid * forward_delta + cos_mid * lateral_delta;
    particles_[i].y +=
      cos_mid * forward_delta - sin_mid * lateral_delta;
    particles_[i].heading = particle_heading;

    if (!std::isfinite(particles_[i].x) ||
        !std::isfinite(particles_[i].y) ||
        !std::isfinite(particles_[i].heading)) {
      particles_[i].x = pose_.x;
      particles_[i].y = pose_.y;
      particles_[i].heading = degToRad(pose_.heading);
    }
  }
}

void ParticleFilter::normalizeWeights() {
  double sum = 0.0;
  for (int i = 0; i < config_.particle_count; ++i) {
    if (!std::isfinite(particles_[i].log_weight) ||
        particles_[i].log_weight < 0.0) {
      particles_[i].log_weight = 0.0;
    }
    sum += particles_[i].log_weight;
  }

  if (!std::isfinite(sum) || sum <= 0.0) {
    const double uniform = 1.0 / config_.particle_count;
    for (int i = 0; i < config_.particle_count; ++i) {
      particles_[i].log_weight = uniform;
    }
  } else {
    for (int i = 0; i < config_.particle_count; ++i) {
      particles_[i].log_weight /= sum;
    }
  }
}

void ParticleFilter::updateWeights() {
  for (int i = 0; i < config_.particle_count; ++i) {
    const double first_likelihood =
      sensorLikelihood(config_.distance1,
                       particles_[i].x,
                       particles_[i].y,
                       particles_[i].heading);
    const double second_likelihood =
      sensorLikelihood(config_.distance2,
                       particles_[i].x,
                       particles_[i].y,
                       particles_[i].heading);

    const bool first_valid = first_likelihood > 0.0 &&
                             std::isfinite(first_likelihood);
    const bool second_valid = second_likelihood > 0.0 &&
                              std::isfinite(second_likelihood);

    double likelihood = 1.0;
    if (first_valid) likelihood *= first_likelihood;
    if (second_valid) likelihood *= second_likelihood;
    if (!std::isfinite(likelihood) || likelihood <= 0.0) {
      likelihood = 1e-300;
    }
    particles_[i].log_weight *= likelihood;
  }

  normalizeWeights();
}

void ParticleFilter::resample() {
  Particle temporary[MAX_PARTICLES];

  effective_sample_size_ = 0.0;
  for (int i = 0; i < config_.particle_count; ++i) {
    effective_sample_size_ +=
      particles_[i].log_weight * particles_[i].log_weight;
  }
  effective_sample_size_ =
    effective_sample_size_ > 0.0
      ? 1.0 / effective_sample_size_
      : 0.0;

  if (effective_sample_size_ >
      config_.resampling_threshold * config_.particle_count) {
    return;
  }

  const double step =
    1.0 / static_cast<double>(config_.particle_count);
  const double start = randomUnit() * step;
  double cumulative = particles_[0].log_weight;
  int index = 0;

  for (int i = 0; i < config_.particle_count; ++i) {
    const double position = start + i * step;
    while (position > cumulative && index < config_.particle_count - 1) {
      ++index;
      cumulative += particles_[index].log_weight;
    }
    temporary[i] = particles_[index];
    temporary[i].x +=
      randomNormal(0.0, config_.resample_position_jitter);
    temporary[i].y +=
      randomNormal(0.0, config_.resample_position_jitter);
    temporary[i].heading =
      wrapAngleRad(temporary[i].heading +
                   randomNormal(0.0,
                     degToRad(config_.resample_heading_jitter_deg)));
    temporary[i].log_weight =
      1.0 / static_cast<double>(config_.particle_count);
  }

  for (int i = 0; i < config_.particle_count; ++i) {
    particles_[i] = temporary[i];
  }
}

void ParticleFilter::estimatePose() {
  double sum_x = 0.0;
  double sum_y = 0.0;
  double sum_sin = 0.0;
  double sum_cos = 0.0;
  double sum_weight = 0.0;

  for (int i = 0; i < config_.particle_count; ++i) {
    const double weight =
      particles_[i].log_weight > 0.0
        ? particles_[i].log_weight
        : 0.0;
    sum_x += particles_[i].x * weight;
    sum_y += particles_[i].y * weight;
    sum_sin += sin(particles_[i].heading) * weight;
    sum_cos += cos(particles_[i].heading) * weight;
    sum_weight += weight;
  }

  const double count =
    sum_weight > 0.0
      ? sum_weight
      : static_cast<double>(config_.particle_count);
  pose_.x = sum_x / count;
  pose_.y = sum_y / count;
  const double mean_heading =
    wrapAngleRad(atan2(sum_sin / count, sum_cos / count));
  pose_.heading = wrapAngleDeg(radToDeg(mean_heading));

  double position_x_error = 0.0;
  double position_y_error = 0.0;
  double heading_error = 0.0;
  for (int i = 0; i < config_.particle_count; ++i) {
    const double weight =
      particles_[i].log_weight > 0.0
        ? particles_[i].log_weight
        : 0.0;
    position_x_error += weight * square(particles_[i].x - pose_.x);
    position_y_error += weight * square(particles_[i].y - pose_.y);
    const double delta = headingDifferenceRad(
      particles_[i].heading, mean_heading);
    heading_error += weight * square(delta);
  }

  uncertainty_.x_std = sqrt(position_x_error / count);
  uncertainty_.y_std = sqrt(position_y_error / count);
  uncertainty_.heading_std =
    radToDeg(sqrt(heading_error / count));
  uncertainty_.effective_sample_ratio =
    effective_sample_size_ /
    static_cast<double>(config_.particle_count);
  if (uncertainty_.effective_sample_ratio < 0.0) {
    uncertainty_.effective_sample_ratio = 0.0;
  } else if (uncertainty_.effective_sample_ratio > 1.0) {
    uncertainty_.effective_sample_ratio = 1.0;
  }
}

void ParticleFilter::update() {
  if (!running_ || !initialized_) {
    return;
  }

  double wheel_position = 0.0;
  bool wheel_valid = readTrackingWheel(wheel_position);
  double wheel_delta = 0.0;
  if (wheel_valid) {
    wheel_delta = wheel_position - tracking_wheel_baseline_;
    if (fabs(wheel_delta) > config_.wheel_reset_jump_inches) {
      tracking_wheel_baseline_ = wheel_position;
      wheel_delta = 0.0;
    } else {
      tracking_wheel_baseline_ = wheel_position;
    }
  }

  double heading_deg = 0.0;
  bool heading_valid = readInertialHeading(heading_deg);
  double heading_delta = 0.0;
  if (heading_valid) {
    double previous = previous_heading_deg_;
    double difference = heading_deg - previous;
    while (difference > 180.0) difference -= 360.0;
    while (difference < -180.0) difference += 360.0;
    heading_delta = degToRad(difference);
    previous_heading_deg_ = heading_deg;
  }

  if (wheel_valid || heading_valid) {
    predict(wheel_valid ? wheel_delta : 0.0,
            heading_valid ? heading_delta : 0.0,
            degToRad(previous_heading_deg_) - 0.5 * heading_delta);
  }

  updateWeights();
  resample();
  estimatePose();
}

ParticlePose ParticleFilter::getPose() const {
  ParticlePose result;
  result.x = pose_.x;
  result.y = pose_.y;
  result.heading = pose_.heading;
  return result;
}

ParticleUncertainty ParticleFilter::getUncertainty() const {
  return uncertainty_;
}

bool ParticleFilter::isInitialized() const {
  return initialized_;
}

bool ParticleFilter::isRunning() const {
  return running_;
}

double ParticleFilter::getEffectiveSampleSize() const {
  return effective_sample_size_;
}
