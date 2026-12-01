#include "Controller.h"

const unsigned long Controller_c::UPDATE_INTERVAL_MS;
const unsigned long Controller_c::TELEMETRY_INTERVAL_MS;
const unsigned long Controller_c::RECOVERY_TIMEOUT_MS;
const uint16_t Controller_c::LINE_THRESHOLD;
constexpr float Controller_c::BASE_PWM;
constexpr float Controller_c::LINE_FOLLOW_GAIN;
constexpr float Controller_c::RECOVERY_LEFT_PWM;
constexpr float Controller_c::RECOVERY_RIGHT_PWM;

Controller_c::Controller_c()
  : update_timer(UPDATE_INTERVAL_MS),
    telemetry_timer(TELEMETRY_INTERVAL_MS) {
  reset();
}

void Controller_c::reset() {
  signal = 0;
  mode = WAITING;
  recovery_start_ms = 0;

  speed_initialised = false;
  last_time_ms = 0;
  last_count_left = 0;
  last_count_right = 0;
  speed_left = 0.0f;
  speed_right = 0.0f;

  deadband_state = DB_IDLE;
  current_pwm = PWM_MIN;
  trial_num = 1;
  sample_num = 0;
  state_start_ms = 0;

  rest_initialised = false;
  rest_count_left = 0;
  rest_count_right = 0;
}

uint8_t Controller_c::getSignal() const {
  return signal;
}

void Controller_c::setSignal(uint8_t requested_signal) {
  if (requested_signal == 0) {
    reset();
    return;
  }

  if (signal == 0) {
    signal = 1;
    mode = FOLLOWING_LINE;
    recovery_start_ms = 0;
  }
}

void Controller_c::update(Robot_c &robot, RobotWifiAP_c &server) {

  // Get the current count of milliseconds since the StampC3 was powered on.
  unsigned long now = robot.getMillis();

  // Check if our TaskTimer_c for the general controller update indicates
  // that it is the correct time to operate.  Note, we give the TaskTimer_c
  // the current count in milliseconds.
  // We do this because we don't want to query the robot faster than at 10ms
  // intervals.
  if (!update_timer.isReady(now)) {

    // TaskTimer_c says it is not ready, so we simply end this call to
    // the controller here by calling return.
    return;
  }

  // The TaskTimer_c was ready, so we now reset the TaskTimer_c so it
  // begins counting again.  We now run the remaining controller code.
  update_timer.resetTimer(now);

  // Ask the robot for latest information on surface reflectance sensors.
  robot.getSurfaceSensors();

  // Ask the robot for the latest encoder information, and then use this
  // to update the odometry on board the StampC3 (see OdometryModel.h).
  bool encoders_ok = robot.getEncoders();
  if (encoders_ok) {
    odometry.update(robot.getLeftEncoderCount(), robot.getRightEncoderCount());
  }

  // Pose estimation from the Pololu 3Pi robot itself.
  robot.getPose();

  // While waiting, a button press sets signal to 1 and starts the physical
  // robot's line follower, even without Processing connected. The transmitted
  // signal also starts an armed Digital Twin live comparison. This is a start
  // control, not a start/stop toggle; further presses are ignored while signal is 1.

  bool start_requested = false;
  bool stop_requested = false;

  for (int i = 0; i < 16 && server.available() > 0; i++) {
    int command = server.read();
    if (command == 'G') {
      start_requested = true;
    }
    if (command == 'S') {
      stop_requested = true;
    }
  }

  if (robot.isButtonPressed()) {
    if (signal == 0 || deadband_state == DB_WAIT_REPOSITION) {
      start_requested = true;
    }
    else {
      stop_requested = true;
    }
  }


  if (stop_requested) {
    if (signal == 1) {
      deadband_state = DB_FINISHED;
      if (robot.setMotorPWM(0, 0)) {
        Serial.println("Experiment stopped");
      }
      else {
        Serial.println("Motor stop failed");
      }
    }
  }

  else if (start_requested && server.clientConnected()) {
    if (signal == 0) {
      setSignal(1);
      speed_initialised = false;
      Serial.println("Measurement started");
    }
    else if (deadband_state == DB_WAIT_REPOSITION) {
      state_start_ms = robot.getMillis();
      rest_initialised = false;
      deadband_state = DB_RESTING;
      Serial.println("Next trial started");
    }
  }
  // The user has started the demonstration, so we run the line following
  // controller code.
  if (signal == 1 && !server.clientConnected()){
    robot.setMotorPWM(0, 0);
    deadband_state = DB_FINISHED;
  }
  if (signal == 1) {
    testDeadband(robot, server, now, encoders_ok);
  }

  // Use another TaskTimer_c to limit how often we transmit telemetry data
  // on WiFi and Serial.
  if (telemetry_timer.isReady(now)) {
    telemetry_timer.resetTimer(now);
//    publishTelemetry(robot, server, now);

  }
}

bool Controller_c::lineDetected(const Robot_c &robot) const {
  // Note: only using the central sensor to detect a line.
  if (robot.surface.reading[2] >= LINE_THRESHOLD) {
    return true;
  }

  return false;
}

void Controller_c::runLineFollower(Robot_c &robot, unsigned long now) {
  bool line_detected = lineDetected(robot);

  if (!line_detected && mode == FOLLOWING_LINE) {
    mode = SEARCHING_FOR_LINE;
    recovery_start_ms = now;
  }

  if (mode == SEARCHING_FOR_LINE) {
    if (line_detected) {
      mode = FOLLOWING_LINE;
    } else if (now - recovery_start_ms >= RECOVERY_TIMEOUT_MS) {
      mode = STOPPED;
    }
  }

  if (mode == STOPPED) {
    robot.setMotorPWM(0, 0);
    return;
  }

  if (mode == SEARCHING_FOR_LINE) {
    robot.setMotorPWM(RECOVERY_LEFT_PWM, RECOVERY_RIGHT_PWM);
    return;
  }

  float error = (float)robot.surface.reading[1] - (float)robot.surface.reading[3];
  float turn = error * LINE_FOLLOW_GAIN;
  robot.setMotorPWM(BASE_PWM - turn, BASE_PWM + turn);
}

void Controller_c::publishTelemetry(Robot_c &robot, RobotWifiAP_c &server, unsigned long timestamp_ms) {
  server.printf(
    "%lu,%.2f,%.2f,%.5f,%d,%d,%ld,%ld,%u,%u,%u,%u,%u,%u\n",
    timestamp_ms,
    odometry.pose.x,
    odometry.pose.y,
    odometry.pose.theta,
    robot.getLeftMotorPWM(),
    robot.getRightMotorPWM(),
    (long)robot.getLeftEncoderCount(),
    (long)robot.getRightEncoderCount(),
    robot.surface.reading[0],
    robot.surface.reading[1],
    robot.surface.reading[2],
    robot.surface.reading[3],
    robot.surface.reading[4],
    signal
  );
  if ( Serial ) { // If serial is connected
    Serial.printf(
      "%lu,%.2f,%.2f,%.5f,%d,%d,%ld,%ld,%u,%u,%u,%u,%u,%u\n",
      timestamp_ms,
      odometry.pose.x,
      odometry.pose.y,
      odometry.pose.theta,
      robot.getLeftMotorPWM(),
      robot.getRightMotorPWM(),
      (long)robot.getLeftEncoderCount(),
      (long)robot.getRightEncoderCount(),
      robot.surface.reading[0],
      robot.surface.reading[1],
      robot.surface.reading[2],
      robot.surface.reading[3],
      robot.surface.reading[4],
      signal
    );
  }
}

void Controller_c::measureWheelSpeed(Robot_c &robot, unsigned long now){
  if (!speed_initialised){
    last_time_ms = now;
    last_count_left = robot.getLeftEncoderCount();
    last_count_right = robot.getRightEncoderCount();
    speed_initialised = true;
    return;
  }
  unsigned long delta_ms = now - last_time_ms;
  if (delta_ms < SPEED_INTERVAL_MS){
    return;
  }
  int32_t count_left = robot.getLeftEncoderCount();

  int32_t count_right = robot.getRightEncoderCount();

  int32_t delta_left = last_count_left - count_left;

  int32_t delta_right = last_count_right - count_right;

  speed_left = ((float)delta_left / delta_ms) * 1000.0f;

  speed_right = ((float)delta_right / delta_ms) * 1000.0f;

  last_count_left = count_left;
  last_count_right = count_right;
  last_time_ms = now;

  Serial.print(speed_left, 3);
  Serial.print(",");
  Serial.println(speed_right, 3);
}

void Controller_c::testDeadband(Robot_c &robot, RobotWifiAP_c &server, unsigned long now, bool encoders_ok){
  if (deadband_state == DB_IDLE){
    current_pwm = PWM_MIN;
    trial_num = 1;
    sample_num = 0;
    if (!robot.setMotorPWM(0, 0)){
      Serial.println("Motor command failed");
      deadband_state = DB_FINISHED;
      return;
    }
    state_start_ms = now;
    deadband_state = DB_RESTING;
    if (!server.printf("payload_g,wheel,direction,PWM," "trial_num,sample_num,delta_ms," "delta_count,speed_cps\n")) {
      deadband_state = DB_FINISHED;
      return;
    }
    return;
  }

  if (deadband_state == DB_RESTING){
    if (!encoders_ok) {
      rest_initialised = false;
      return;
    }

    int32_t rest_left = robot.getLeftEncoderCount();
    int32_t rest_right = robot.getRightEncoderCount();


    if (!rest_initialised) {
      rest_count_left = rest_left;
      rest_count_right = rest_right;
      state_start_ms = now;
      rest_initialised = true;
      return;
    }


    if (rest_left != rest_count_left || rest_right != rest_count_right) {
      rest_count_left = rest_left;
      rest_count_right = rest_right;
      state_start_ms = now;
      return;
    }


    if (now - state_start_ms < REST_TIME_MS) {
      return;
    }
    rest_initialised = false;

    if (now - state_start_ms < REST_TIME_MS){
      return;
    }
    if (!encoders_ok){
      return;
    }


    last_count_left = robot.getLeftEncoderCount();
    last_count_right = robot.getRightEncoderCount();
    sample_num = 0;

    // Activate left motor only

    if (!robot.setMotorPWM(current_pwm, current_pwm)){
      robot.setMotorPWM(0, 0);
      Serial.println("Motor command failed");
      deadband_state = DB_FINISHED;
      return;
    }
    last_time_ms = robot.getMillis();
    state_start_ms = last_time_ms;
    deadband_state = DB_RUNNING;
    return;
  }


  if (deadband_state == DB_RUNNING){
    unsigned long delta_ms = now - last_time_ms;
    unsigned long elapsed_ms = now - state_start_ms;
    if (encoders_ok && delta_ms >= SPEED_INTERVAL_MS){
      int32_t count_left = robot.getLeftEncoderCount();
      int32_t count_right = robot.getRightEncoderCount();
      int32_t delta_count_left = last_count_left - count_left;
      int32_t delta_count_right = last_count_right - count_right;

      speed_left =((float)delta_count_left / delta_ms) * 1000.0f;
      speed_right =((float)delta_count_right / delta_ms) * 1000.0f;

      last_count_left = count_left;
      last_count_right = count_right;
      last_time_ms = now;
      sample_num++;

      bool sent_left = server.printf("%d,left,forward,%d,%d,%d,%lu,%ld,%.3f\n", PAYLOAD_G, current_pwm, trial_num, sample_num, delta_ms, (long)delta_count_left, speed_left);
      bool sent_right = server.printf("%d,right,forward,%d,%d,%d,%lu,%ld,%.3f\n", PAYLOAD_G, current_pwm, trial_num, sample_num, delta_ms, (long)delta_count_right, speed_right);

      if (!sent_left || !sent_right){
        robot.setMotorPWM(0, 0);
        deadband_state = DB_FINISHED;
        Serial.println("WiFi transmission failed");
        return;
      }
    }


    if (elapsed_ms >= RUN_TIME_MS || sample_num >= NUM_SAMPLES){
      if (!robot.setMotorPWM(0, 0)){
        Serial.println("Motor stop failed");
        deadband_state = DB_FINISHED;
        return;
      }
      current_pwm += PWM_STEP;
      trial_num++;
      if (current_pwm > PWM_MAX){
        deadband_state = DB_FINISHED;
      }
      else{
        state_start_ms = robot.getMillis();
        deadband_state = DB_WAIT_REPOSITION;
        server.printf("Reposition robot for PWM %d\n", current_pwm);
      }
    }
    return;
  }

  if (deadband_state == DB_WAIT_REPOSITION){
    return;
  }

  if (deadband_state == DB_FINISHED) {
    if (robot.setMotorPWM(0, 0)) {
      if (current_pwm > PWM_MAX) {
        server.printf("Experiment finished\n");
        Serial.println("Experiment finished");
      }
      else {
        server.printf("Experiment aborted\n");
        Serial.println("Experiment aborted");
      }
      reset();
    }
  else {
      Serial.println("Motor stop failed");
  }
}
}