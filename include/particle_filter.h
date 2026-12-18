#pragma once

#include "vex.h"

#include <stdint.h>

struct ParticlePose {
  double x;
  double y;
  double heading;
};

struct ParticleUncertainty {
  double x_std;
  double y_std;
  double heading_std;
  double effective_sample_ratio;
};

struct DistanceSensorConfig {
  vex::distance* sensor;
  double mount_x;
  double mount_y;
  double mount_angle_deg;
  double measurement_sigma;
  double min_valid_inches;
  double max_valid_inches;
};

struct ParticleFilterConfig {
  double field_width;
  double field_height;
  double field_origin_x;
  double field_origin_y;

  vex::rotation* tracking_wheel;
  double tracking_wheel_diameter;
  double tracking_wheel_offset;
  int tracking_wheel_direction;
  double tracking_wheel_distance_scale;

  vex::inertial* inertial_sensor;
  double heading_offset_deg;
  int heading_direction;

  DistanceSensorConfig distance1;
  DistanceSensorConfig distance2;

  int particle_count;
  int update_interval_ms;
  double resampling_threshold;

  double initial_x_std;
  double initial_y_std;
  double initial_heading_std_deg;
  double wheel_noise_per_inch;
  double wheel_noise_at_rest;
  double lateral_noise_per_inch;
  double lateral_noise_at_rest;
  double heading_noise_per_deg;
  double heading_noise_at_rest_deg;

  double wheel_reset_jump_inches;
  double outlier_probability;
  double resample_position_jitter;
  double resample_heading_jitter_deg;
};

class ParticleFilter {
public:
  static const int MAX_PARTICLES = 256;

  struct Particle {
    double x;
    double y;
    double heading;
    double log_weight;
  };

  explicit ParticleFilter(const ParticleFilterConfig& config);

  void setPose(double x, double y, double heading_deg);
  void start();
  void stop();
  void update();
  void reset();

  ParticlePose getPose() const;
  ParticleUncertainty getUncertainty() const;
  bool isInitialized() const;
  bool isRunning() const;
  double getEffectiveSampleSize() const;

  static ParticleFilterConfig defaultConfig();

private:
  ParticleFilterConfig config_;
  Particle particles_[MAX_PARTICLES];
  ParticlePose pose_;
  ParticleUncertainty uncertainty_;

  bool initialized_;
  volatile bool running_;
  double tracking_wheel_baseline_;
  double previous_heading_deg_;
  double effective_sample_size_;
  vex::task task_handle_;

  uint32_t random_state_;

  double randomUnit();
  double randomNormal(double mean, double standard_deviation);
  double wrapAngleRad(double angle) const;
  double wrapAngleDeg(double angle) const;
  double headingDifferenceRad(double a, double b) const;
  double rayWallDistance(double sensor_x, double sensor_y,
                         double direction_rad) const;
  void initializeParticles();
  void predict(double wheel_delta_inches, double heading_delta_rad,
               double heading_midpoint_rad);
  void updateWeights();
  void normalizeWeights();
  void resample();
  void estimatePose();
  double sensorLikelihood(const DistanceSensorConfig& sensor_config,
                          double particle_x, double particle_y,
                          double particle_heading) const;
  bool readTrackingWheel(double& wheel_position_inches);
  bool readInertialHeading(double& heading_deg);

  static int taskEntry();
  static ParticleFilter* active_filter_;
};
