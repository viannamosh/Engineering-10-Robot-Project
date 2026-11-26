#pragma region VEXcode Generated Robot Configuration
// Make sure all required headers are included.
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>


#include "vex.h"

using namespace vex;

// Brain should be defined by default
brain Brain;


// START V5 MACROS
#define waitUntil(condition)                                                   \
  do {                                                                         \
    wait(5, msec);                                                             \
  } while (!(condition))

#define repeat(iterations)                                                     \
  for (int iterator = 0; iterator < iterations; iterator++)
// END V5 MACROS


// Robot configuration code.
motor right_motor = motor(PORT1, ratio18_1, true);

motor left_motor = motor(PORT10, ratio18_1, true);

limit LimitSwitchA = limit(Brain.ThreeWirePort.A);
motor arm = motor(PORT3, ratio18_1, true);

sonar getOut = sonar(Brain.ThreeWirePort.C);


// generating and setting random seed
void initializeRandomSeed(){
  int systemTime = Brain.Timer.systemHighResolution();
  double batteryCurrent = Brain.Battery.current();
  double batteryVoltage = Brain.Battery.voltage(voltageUnits::mV);

  // Combine these values into a single integer
  int seed = int(batteryVoltage + batteryCurrent * 100) + systemTime;

  // Set the seed
  srand(seed);
}



void vexcodeInit() {

  //Initializing random seed.
  initializeRandomSeed(); 
}


// Helper to make playing sounds from the V5 in VEXcode easier and
// keeps the code cleaner by making it clear what is happening.
void playVexcodeSound(const char *soundName) {
  printf("VEXPlaySound:%s\n", soundName);
  wait(5, msec);
}

#pragma endregion VEXcode Generated Robot Configuration

// ‼️‼️‼️ WARNING: low level driver code below, DO NOT TOUCH ☠️☠️☠️
#pragma region E10 IRB Adapter Code

#include <cstdbool>
#include <cstddef>
#include <cstdio>
#include <cstdlib>

#include <array>
#include <iterator>

namespace e10 {
/**
 * @brief Hardware abstraction adapter for the E10 IRB sensor board.
 *
 * Communicates with the E10 adapter over a VEX smart port serial connection.
 * A background sampling thread continuously polls the board for IR beacon
 * measurements and camera object detections, caching the latest values so
 * callers can read them without blocking on I/O.
 *
 * Construct one instance per physical adapter and call `measure_1kHz()`,
 * `measure_10kHz()`, or `get_detected_object()` from the main loop.
 */
class adapter
{
public:
  /**
   * @brief A single infrared beacon measurement from one of the IR receivers.
   *
   * Each measurement contains the direction of the strongest detected IR signal
   * (which photo diode fired) and the intensity of that signal. The raw byte
   * array is populated by the adapter's background thread via a serial request
   * to the E10 board.
   */
  struct ir_measurement
  {
    // Photo diode command byte indicies
    static constexpr auto diode_number = 0;
    static constexpr auto intensity_value = 1;
    static constexpr auto max_intensity_mask = static_cast<uint8_t>(~(1U << 7));

    /**
     * @brief Minimum valid direction index (leftmost photo diode).
     * @return int - always 0
     */
    constexpr int min_direction() const noexcept { return 0; }

    /**
     * @brief Maximum valid direction index (rightmost photo diode).
     * @return int - always 7, giving 8 discrete directions (0–7)
     */
    constexpr int max_direction() const noexcept { return 7; }

    /**
     * @brief Minimum detectable signal intensity.
     * @return int - always 0 (no signal)
     */
    constexpr int min_intensity() const noexcept { return 0; }

    /**
     * @brief Maximum detectable signal intensity.
     * @return int - always 127
     */
    constexpr int max_intensity() const noexcept { return max_intensity_mask; }

    /**
     * @brief Index of the photo diode that received the strongest IR signal.
     *
     * The value is in the range [min_direction(), max_direction()] where 0 is
     * the leftmost diode and 7 is the rightmost. A value near the center (3–4)
     * means the beacon is approximately straight ahead.
     *
     * @return int - direction index in [0, 7]
     */
    int direction() const noexcept { return raw[diode_number]; }

    /**
     * @brief Strength of the detected IR signal.
     *
     * The value is in the range [min_intensity(), max_intensity()]. Values
     * below a small threshold (e.g. 10) typically indicate ambient IR noise
     * rather than a real beacon signal.
     *
     * @return int - signal intensity in [0, 127]
     */
    int intensity() const noexcept
    {
      return raw[intensity_value] & max_intensity_mask;
    }

    /**
     * @brief Equality comparison against another measurement.
     * @param other - measurement to compare against
     * @return true if every byte of the raw payload matches
     */
    bool operator==(const ir_measurement& other) const noexcept
    {
      return raw == other.raw;
    }

    std::array<uint8_t, 3> raw{};
  };

  /**
   * @brief Bounding-box data for a single object detected by the camera.
   *
   * The camera frame is 640 × 480 pixels. All coordinate and size values are
   * in pixels, assembled from two-byte little-endian pairs in the raw payload.
   * A `width()` of zero means no object was detected in the current frame.
   */
  struct detected_object
  {
    // Object recognition byte indicies
    static constexpr auto x_center_low = 0;
    static constexpr auto x_center_hi = 1;
    static constexpr auto y_center_low = 2;
    static constexpr auto y_center_hi = 3;
    static constexpr auto block_width_low = 4;
    static constexpr auto block_width_hi = 5;
    static constexpr auto block_height_low = 6;
    static constexpr auto block_height_hi = 7;

    /**
     * @brief Horizontal resolution of the camera sensor in pixels.
     * @return float - always 640
     */
    constexpr float camera_width() const noexcept { return 640; }

    /**
     * @brief Vertical resolution of the camera sensor in pixels.
     * @return float - always 480
     */
    constexpr float camera_height() const noexcept { return 480; }

    /**
     * @brief Horizontal center of the detected object's bounding box.
     * @return int - x coordinate in pixels, 0 to 639
     */
    int x_center() const noexcept
    {
      return (raw[x_center_hi] << 8) | raw[x_center_low];
    }

    /**
     * @brief Vertical center of the detected object's bounding box.
     * @return int - y coordinate in pixels, 0 to 479
     */
    int y_center() const noexcept
    {
      return (raw[y_center_hi] << 8) | raw[y_center_low];
    }

    /**
     * @brief Width of the detected object's bounding box.
     *
     * A value of 0 indicates that no object was detected in the current frame.
     *
     * @return int - bounding box width in pixels
     */
    constexpr int width() const noexcept
    {
      return (raw[block_width_hi] << 8) | raw[block_width_low];
    }

    /**
     * @brief Height of the detected object's bounding box.
     * @return int - bounding box height in pixels
     */
    constexpr int height() const noexcept
    {
      return (raw[block_height_hi] << 8) | raw[block_height_low];
    }

    /**
     * @brief Equality comparison against another detected_object.
     * @param other - object to compare against
     * @return true if every byte of the raw payload matches
     */
    bool operator==(const detected_object& other) const
    {
      return raw == other.raw;
    }

    using data_array = std::array<uint8_t, 9>;
    data_array raw{};
  };

  /**
   * @brief Construct an adapter and begin background sampling.
   *
   * Launches an internal VEX thread that repeatedly polls the E10 board over
   * the specified smart port. The thread retries the port open automatically
   * if the initial open fails.
   *
   * @param p_port - VEX smart port number (1–21) the E10 adapter is plugged
   * into
   */
  adapter(uint8_t p_port)
    : m_sampling_thread(sampling_thread, this)
    , m_port(p_port)
  {
  }

  /**
   * @brief Return the latest measurement from the 1 kHz IR receiver.
   *
   * Reads from a cache that is updated by the background sampling thread.
   * The read is performed with a torn-write guard: the value is sampled twice
   * and retried until both reads agree, ensuring a consistent snapshot even
   * though the cache update is not atomic.
   *
   * @return ir_measurement - most recent low-frequency IR beacon measurement
   */
  ir_measurement measure_1kHz()
  {
    ir_measurement result1, result2;
    do {
      result1 = m_cached_low;
      result2 = m_cached_low;
    } while (not(result1 == result2));

    return result1;
  }

  /**
   * @brief Return the latest measurement from the 10 kHz IR receiver.
   *
   * Reads from a cache that is updated by the background sampling thread.
   * Uses the same torn-write guard as `measure_1kHz()`.
   *
   * @return ir_measurement - most recent high-frequency IR beacon measurement
   */
  ir_measurement measure_10kHz()
  {
    ir_measurement result1, result2;
    do {
      result1 = m_cached_high;
      result2 = m_cached_high;
    } while (not(result1 == result2));

    return result1;
  }

  /**
   * @brief Return the latest object detection result from the camera.
   *
   * Reads from a cache that is updated by the background sampling thread.
   * Uses the same torn-write guard as `measure_1kHz()`. Check
   * `detected_object::width() == 0` to determine whether any object is
   * currently visible.
   *
   * @return detected_object - most recent camera object detection
   */
  detected_object get_detected_object()
  {
    detected_object result1, result2;
    do {
      result1 = m_cached_camera;
      result2 = m_cached_camera;
    } while (not(result1 == result2));
    

    return result1;
  }

  ~adapter() { fclose(m_port_file); }

private:
  template<size_t Length>
  struct request_response
  {
    request_response(bool p_valid)
      : valid(p_valid)
    {
    }
    request_response() {}
    std::array<uint8_t, Length> data{};
    bool valid = false;
  };

  static int sampling_thread(void* p_args)
  {
    auto* self = static_cast<adapter*>(p_args);
    self->sampling_thread_impl();
    return 0;
  }

  int sampling_thread_impl()
  {
    while (m_port_file == nullptr) {
      printf("Opening port %u\n", m_port);

      // Clear everything and wait
      m_cached_low = {};
      m_cached_high = {};
      m_cached_camera = {};

      // Attempt to open port ==================================================

      constexpr char const path_template[] = "/dev/port%u";
      // Add 3 for the 3 letters of 256 (max 8-bit value) and + 1 for null
      // character.
      constexpr size_t buffer_length = sizeof(path_template) + 3 + 1;
      std::array<char, buffer_length> port_path{};
      snprintf(port_path.data(), port_path.size(), path_template, m_port);
      m_port_file = fopen(port_path.data(), "wb+");

      if (m_port_file == nullptr) {
        printf("Opening port %u FAILED!\n", m_port);
        vex::wait(1, seconds);
      }
    }

    while (true) {
      // =======================================================================
      // --- High Buffer Processing ---
      // =======================================================================
      {
        auto const buffer = request_data<sizeof(ir_measurement)>('h');
        if (buffer.valid) {
          // NOTE: this 3-byte assignment is not atomic. measure_10kHz() must
          // double check the result for information tearing before returning
          // the value.
          m_cached_high.raw = buffer.data;
        }
        vex::wait(10, msec);
      }

      // =======================================================================
      // --- Camera Buffer Processing ---
      // =======================================================================
      {
        auto const buffer = request_data<sizeof(detected_object)>('c');
        if (buffer.valid) {
          // NOTE: this 9-byte assignment is not atomic. get_detected_object()
          // must double check the result for information tearing before
          // returning the value.
          m_cached_camera.raw = buffer.data;
        }
        vex::wait(10, msec);
      }
      // =======================================================================
      // --- Low Buffer Processing ---
      // =======================================================================
      {
        auto const buffer = request_data<sizeof(ir_measurement)>('l');
        if (buffer.valid) {
          // NOTE: this 3-byte assignment is not atomic. measure_1kHz() must
          // double check the result for information tearing before returning
          // the value.
          m_cached_low.raw = buffer.data;
        }
        vex::wait(10, msec);
      }
    }
    return 0;
  }

  template<typename Iterator>
  void print_failed_response(char p_command,
                             Iterator p_begin,
                             Iterator p_cursor,
                             Iterator p_end)
  {
    auto const bytes_read = std::distance(p_begin, p_cursor - 1);
    auto const bytes_remaining = std::distance(p_cursor, p_end);
    printf("Command '%c' response failed! %u bytes read. %u bytes remaining \n",
           p_command,
           bytes_read,
           bytes_remaining);
    printf("    Contents: [");
    for (auto index = p_begin; index != p_cursor + 1; index++) {
      printf("0x%02X, ", *index);
    }
    printf("]\n");
  }

  template<size_t ObjectSize>
  request_response<ObjectSize> request_data(char p_command)
  {
    static_assert(ObjectSize >= 2,
                  "ObjectSize must be equal to or greater than 1.");
    request_response<ObjectSize> response{};

    if (m_port_file == NULL) {
      printf("Port not open...\n");
      return false;
    }

    auto const bytes_written =
      fwrite(&p_command, sizeof(p_command), 1, m_port_file);
    if (bytes_written != sizeof(p_command)) {
      printf("Failed write to port, %zu bytes written.\n", bytes_written);
      return false;
    }

    auto iterator = response.data.begin();
    auto const end = response.data.end();
    // The last byte of the response is the checksum
    auto const response_checksum = response.data.end() - 1;

    // Attempts cap is set to 100 after measuring (printing) the number of
    // attempts needed to capture all bytes which came out to be between 81
    // and 86.
    for (int attempts = 0; attempts < 100 and iterator != end; attempts++) {
      vex::wait(1, msec);
      auto const read_length = std::distance(iterator, end);
      auto const bytes_read = fread(/* address = */ iterator,
                                    /* element_size = */ sizeof(*iterator),
                                    /* element_count = */ read_length,
                                    /* file_stream = */ m_port_file);
      // Advance the iterator `bytes_read` number of elements (bytes)
      iterator += bytes_read;
    }

    // Didn't reach the end of the response buffer
    if (std::distance(iterator, end) != 0) {
      auto const begin = response.data.begin();
      print_failed_response(p_command, begin, iterator, end);
      return false;
    }

    // Calculate the checksum
    uint8_t calculated_checksum = 0;
    for (auto index = response.data.begin(); index != response_checksum;
         index++) {
      calculated_checksum += *index;
    }

    if (calculated_checksum != *response_checksum) {
      auto const begin = response.data.begin();
      printf("Bad Checksum! Calculated: 0x%02X, Received: 0x%02X\n",
             calculated_checksum,
             *response_checksum);
      print_failed_response(p_command, begin, iterator, end);
      return false;
    }

    response.valid = true;
    return response;
  }

  FILE* m_port_file = nullptr;
  vex::thread m_sampling_thread;
  detected_object m_cached_camera{};
  ir_measurement m_cached_high{};
  ir_measurement m_cached_low{};
  uint8_t m_port{};
};

/**
 * @brief Print out data pertaining to the e10::adapter
 *
 * This function prints out a message if it is called, if at least 100ms has
 * passed since it was last called OR the mission state that is provided has
 * changed from the last state that was passed
 *
 * @param p_sensor - e10 adapter to get sensor information from
 * @param p_current_state - mission state to print to the console
 */
void
print_sensor_data(e10::adapter& p_sensor)
{
  // Amount of time to wait before printing (in milliseconds)
  static unsigned constexpr print_period_ms = 100;

  // This timer is used to determine when the screen should be updated again.
  static vex::timer print_timer;

  // Holds the number of times a print has occurred. This is a helpful
  // diagnostic which can be used from the programmer to determine if their code
  // is stuck in an infinite loop somewhere in the state machine. If that is the
  // case, then the print function won't happen and the print counter on the
  // screen will be locked to the previous value that was printed. When this
  // occurs, thats a hint to check the code for places where it may be stuck.
  static unsigned print_counter = 0;

  if (print_timer.time(msec) > print_period_ms) {
    // Extract measurements from IRB and camera
    auto const low_ir = p_sensor.measure_1kHz();
    auto const high_ir = p_sensor.measure_10kHz();
    auto const detected_object = p_sensor.get_detected_object();
    // NOTE: The text, when rendered on the screen, has a height of 20 pixels.
    // This means that the x-position of the text should be in multiples of 20.
    Brain.Screen.printAt(10, 20, " Print count | %u", print_counter);
    Brain.Screen.printAt(10,
                         40,
                         " 1kHz Beacon | dir: %u, intensity: %03u",
                         low_ir.direction(),
                         low_ir.intensity());
    Brain.Screen.printAt(10,
                         60,
                         "10kHz Beacon | dir: %u, intensity: %03u",
                         high_ir.direction(),
                         high_ir.intensity());
    Brain.Screen.printAt(10,
                         80,
                         " Camera Data | (x: %03u, y: %03u) (%03u X %03u)  ",
                         detected_object.x_center(),
                         detected_object.y_center(),
                         detected_object.width(),
                         detected_object.height());

    // Reset the print timer back to 0 and wait for it to climb above 100ms
    // before we print again.
    print_timer.clear();
    // Increment the print timer to indicate that a print has occurred.
    print_counter++;
    // Record the current state to match against the next call of this function
  }
}
} // namespace e10

#pragma endregion E10 IRB Adapter Code
// ‼️‼️‼️ WARNING: low level driver code above, DO NOT TOUCH ☠️☠️☠️

// Configure Adapter Port (DO NOT CHANGE)
constexpr int port_number = 2;
e10::adapter sensor(port_number);

// Global Variables
int freq, ambient_level, slow_level, stop_level, steer_sensitivity_beacon, forward_speed, slow_speed, spin_speed;
float steer_sensitivity_object;
// initialize PD_sum.
int PD_sum;
// initialize max_no
int max_no = 0;
// initialize infrared and target color
auto infrared = sensor.measure_1kHz();

/*Reads the intensity of the IR signal recieved by the sensor.*/
int Expose_and_read()
{  
  return infrared.intensity();
}

/*Read_PD collects PD_sum which is the intensity of the ir frequency.
PD_sum is a measure of the distance between the robot and the beacon.*/
void ReadPD()
{
  if(freq == 0)
  {
    infrared = sensor.measure_1kHz();
  }
  else if(freq == 1)
  {
    infrared = sensor.measure_10kHz();
  }

  PD_sum = Expose_and_read();
}

/*This function compares the magnitude of the variables PD0~PD7 and stores number 
of the photo diode that has the maximum value in max_no.*/
void Find_max()
{
  max_no = infrared.direction();
}

/*
Limits results of move function to max speed	and output to the motors*/
int limit_pwm(int temp)
{
	int limited = 0;

	if(temp > 100){
		limited = 100;
	} else if (temp < -100){
		limited = -100;
	} else{
		limited = temp;
	}

	return limited;
}

/*Move function helps to check if beacon is found or otherwise it will be search mode	 looking for the beacon.
This function also calculates the speed, steering sensitivity and the heading direction so the robot moves to beacon*/
void Move()
{
	int tempSpeed = 0;
	int error = 4 - max_no;//heading direction error , if PD4==max_no, then no error
	int steer = error * steer_sensitivity_beacon;//steering effort is proportioinal to heading error
	int speed = forward_speed;//forward speed (normal speed)

	if(PD_sum < ambient_level){ // looking for the beacon if background noise is
		speed = 0;//serach mode=>no forward motion
		steer = -spin_speed;//search mode =>spin
	}
	if(PD_sum > slow_level){//Beacon is near!
		speed = slow_speed;//slow down
	}
	// deleted the stop statement when the beacon is found, because we'll	 use the limit switch to stop the motors	which is more reliable.
	tempSpeed = limit_pwm(steer + speed);
  right_motor.spin(forward, tempSpeed, percent);
	tempSpeed = limit_pwm(steer - speed);
	left_motor.spin(forward, tempSpeed, percent);
}

/*
Function used to find and move to an object using Husky camera with E10 Adapter. Move to object if detected.
If no object detected, rotate.
*/
void move_to_object()
{
  auto detected_object = sensor.get_detected_object(); // Get object data from camera
  float center_target = detected_object.camera_width() / 2; // Camera width is always 640p, center is at 320p
  float error = detected_object.x_center() - center_target; // Find difference between center of camera and center of object
  float steer = error * steer_sensitivity_object; // Steering error must be reduced to prevent over correction
	float speed = forward_speed;//forward speed (normal speed)
  float tempSpeed = 0.0;
  float steer_offset = steer * speed; // Calculate final offset

  if(detected_object.width() == 0) // If no object detected rotate
  {
    right_motor.spin(forward, spin_speed, percent);
    left_motor.spin(forward, spin_speed, percent);
    return;
  }

  float left_speed = forward_speed + steer_offset; // Adjust speeds using offset
  float right_speed = forward_speed - steer_offset;

	tempSpeed = limit_pwm(left_speed); // Dont allow motor speeds to be greater than max
  right_motor.spin(forward, tempSpeed, percent);
	tempSpeed = limit_pwm(right_speed);
	left_motor.spin(forward, -tempSpeed, percent);
}

/*
The GOBEACON main program essentially sets up all the configuration variables and repeatedly
execute the three routines: Read_PD, find_max, and move.*/
int main()
{
  freq = 1; // 0 = 1khz (red) 1 = 10khz (green)
	ambient_level = 3; // used in 'move'
	slow_level = 40;// used in move
	steer_sensitivity_beacon = 5;//used in move (for beacon)
  steer_sensitivity_object = 0.0015f; // used in move_to_object
	forward_speed = 25;//forward speed , used in move
	slow_speed = 27;//slow speed , used in move
	spin_speed = 8;//spin speed (for searching mode), needs to be low when searching for object, can be increased for beacon 
  bool search_colored_object = true;
  bool run = true;


  while(run){
    print_sensor_data(sensor);
    if(search_colored_object)//search for object
    {
      move_to_object();
      
      if(LimitSwitchA.pressing() == 1){
        right_motor.spin(reverse, 20, percent); 
        left_motor.spin(forward, 20, percent);
        wait(1, seconds); 

        right_motor.stop();
        left_motor.stop();

        search_colored_object = false;

        }
    }
    else//search for beacon
    {
      ReadPD();
      Find_max();
      Move();

      if(LimitSwitchA.pressing()){
        right_motor.stop();
        left_motor.stop();
        
        
        // arm code
        arm.setPosition(0, degrees);
        arm.spinToPosition(1275, degrees, 95, velocityUnits::pct, true);
        arm.stop(); 
        wait(1, seconds); 
        arm.spinToPosition(1180, degrees, 50, velocityUnits::pct, true);
        ReadPD();
        wait(1, seconds); 

        /*if(PD_sum > ambient_level){
          while(true){
            arm.spinToPosition(1275, degrees, 50, velocityUnits::pct, true);
            arm.stop(); 
            wait(2, seconds); 
            arm.spinToPosition(1180, degrees, 50, velocityUnits::pct, true);
            ReadPD(); 
            if(PD_sum > ambient_level)
           {
            break;
          }
          }
        }
      */

        //find exit

        double dist = getOut.distance(inches); 
        bool inside = true;

        while(inside){
          right_motor.spin(reverse, 10, percent); 
          left_motor.spin(reverse, 10, percent); 

          if(getOut.distance(inches) > dist){
            dist = getOut.distance(inches);
            right_motor.spin(forward, 30, percent); 
            left_motor.spin(reverse, 30, percent);
          }

          if(dist > 144){
            right_motor.spin(forward, 90, percent); 
            left_motor.spin(reverse, 90, percent); 
            wait(3, seconds); 
            inside = false;
            run = false;
            right_motor.stop();
            left_motor.stop();
          }
        }

      }
    }
    wait(1, msec); // Wait 1 ms before looping again.
  }
  //spin 
   for(int i = 0; i < 3; i++){
     right_motor.spin(forward, 30, percent); 
     left_motor.spin(forward, 30, percent); 
     wait(500, msec);
     right_motor.spin(reverse, 30, percent); 
     left_motor.spin(reverse, 30, percent); 
     wait(500, msec);
   }

   right_motor.stop(); 
   left_motor.stop();



}