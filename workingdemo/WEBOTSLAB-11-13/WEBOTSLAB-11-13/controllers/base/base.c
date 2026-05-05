
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <webots/camera.h>
#include <webots/distance_sensor.h>
#include <webots/motor.h>
#include <webots/robot.h>
#include <time.h>
#include <stdbool.h>
#include <math.h>
#include <webots/receiver.h>


#define MAX_SENSOR_NUMBER 16
#define RANGE (1024 / 2)
#define BOUND(x, a, b) (((x) < (a)) ? (a) : ((x) > (b)) ? (b) : (x))

static WbDeviceTag sensors[MAX_SENSOR_NUMBER], camera, left_motor, right_motor, receiver;
static double matrix[MAX_SENSOR_NUMBER][2];
static int num_sensors;
static double range;
static int time_step = 0;
static double max_speed = 0.0;
static double speed_unit = 1.0;
static int camera_enabled;
static int width,height;
static WbDeviceTag receiver;
#define COMMUNICATION_CHANNEL 1


// Energy system variables //
static double energy = 100.0;
static double energy_decay = 0.025;
static double recharge_rate = 0.1;

static void initialize() {
  wb_robot_init();
  time_step = wb_robot_get_basic_time_step();
  // --- Receiver setup (for predator messages) ---
  receiver = wb_robot_get_device("receiver");
  if (receiver == 0) {
    printf("WARNING: receiver device not found. Check the robot has a Receiver named 'receiver'.\n");
  } else {
    wb_receiver_enable(receiver, time_step);
  
    // Not strictly required, but keeps comms consistent
    wb_receiver_set_channel(receiver, COMMUNICATION_CHANNEL);
  
    printf("Receiver enabled on channel %d\n", COMMUNICATION_CHANNEL);
  }

  const char khepera_name[] = "ds0";
  char sensors_name[5];
  const double(*temp_matrix)[2];
  camera_enabled = 1;
  range = RANGE;
  const double khepera3_matrix[9][2] = {{-5000, -5000},  {-20000, 40000}, {-30000, 50000}, {-70000, 70000}, {70000, -60000},
                                        {50000, -40000}, {40000, -20000}, {-5000, -5000},  {-10000, -10000}};
  const double khepera3_max_speed = 19.1;
  const double khepera3_speed_unit = 0.00053429;
  num_sensors = 9;
  sprintf(sensors_name, "%s", khepera_name);
  temp_matrix = khepera3_matrix;
  range = 2000;
  max_speed = khepera3_max_speed;
  speed_unit = khepera3_speed_unit;
  int i;
  for (i = 0; i < num_sensors; i++) {
    sensors[i] = wb_robot_get_device(sensors_name);
    wb_distance_sensor_enable(sensors[i], time_step);
    if ((i + 1) >= 10) {
      sensors_name[2] = '1';
      sensors_name[3]++;
      if ((i + 1) == 10) {
        sensors_name[3] = '0';
        sensors_name[4] = '\0';
      }
    } else
      sensors_name[2]++;
      
    int j;
    for (j = 0; j < 2; j++)
      matrix[i][j] = temp_matrix[i][j];
  }

  left_motor = wb_robot_get_device("left wheel motor");
  right_motor = wb_robot_get_device("right wheel motor");
  wb_motor_set_position(left_motor, INFINITY);
  wb_motor_set_position(right_motor, INFINITY);
  wb_motor_set_velocity(left_motor, 0.0);
  wb_motor_set_velocity(right_motor, 0.0);
  camera_enabled =1;
  if (camera_enabled == 1) {
    camera = wb_robot_get_device("camera");
    wb_camera_enable(camera, time_step);
    
    width = wb_camera_get_width(camera); // all camera use same 
    height = wb_camera_get_height(camera);
  }
}

    /*  Your code under here. Don't touch the above, unless you are happy to fix it yourself! it. */


#define NEED_HIGH 50.0      // for important need
#define NEED_SATISFIED 15.0 // when its good enough to move on


int i;
static double hunger = 0.0;
static double thirst = 0.0;
static double heat = 0.0;
void readIR(double *values){
  for(i = 0; i < num_sensors; i++){
    values[i]= wb_distance_sensor_get_value(sensors[i]);
  }
}

double ir_values[9];

static void move(double l,double r){
  wb_motor_set_velocity(left_motor, l);
  wb_motor_set_velocity(right_motor, r);
}

static int threat_timer = 0;  // how long robot keeps evading after detecting threat
#define THREAT_HOLD_STEPS 20  // 20 timesteps of evasion after detection
#define THREAT_THRESHOLD 120.0  

int r = 0, g = 0, b = 0;

// run and turn(roaming) search
typedef enum { ROAM_RUN = 0, ROAM_TURN, ROAM_SCAN } RoamMode;

static RoamMode roam_mode = ROAM_RUN;

static int roam_timer = 0;     // counts down steps remaining in current mode
static int roam_turn_dir = 1;  
static double turn_strength = 1.0;  

static int scan_timer = 0;

#define SCAN_STEPS_DEFAULT  15   // short pause after long stride
#define SCAN_TURN_STEPS  18   // short spin to pick a fresh heading

#define RUN_STEPS_DEFAULT   1200   // long straight run 
#define TURN_STEPS_DEFAULT   15   // short random turn 


#define EDGE_THRESHOLD  220   // IR reading close to wall/edges
#define EDGE_HOLD_STEPS 35      // how long to keep turning away
static int edge_timer = 0;
static int edge_turn_dir = 1;   

#define URGENT_FOOD   70.0
#define URGENT_WATER  70.0
#define URGENT_COOL   70.0
#define URGENT_ENERGY 25.0


static void cam_read_floor_rgb(int *R, int *G, int *B) {
  if (!camera_enabled) { *R = *G = *B = 0; return; }
  const unsigned char *image = wb_camera_get_image(camera);
  if (!image) { *R = *G = *B = 0; return; }

  int cx = width / 2;
  int cy = height - 3;
  int half = 2;

  long rs = 0, gs = 0, bs = 0;
  int count = 0;

  for (int dy = -half; dy <= half; dy++){
    for(int dx = -half; dx <= half; dx++){
      int x = cx + dx;
      int y = cy + dy;
      if (x < 0 || x >= width || y < 0 || y >= height) continue;
      rs += wb_camera_image_get_red (image, width, x, y);
      gs += wb_camera_image_get_green (image, width, x, y);
      bs += wb_camera_image_get_blue (image, width, x, y);
      count++; 
    }
  }
  if (count == 0) { *R = *G = *B = 0; return; }
  *R = (int)(rs / count);
  *G = (int)(gs / count);
  *B = (int)(bs / count);
}

typedef enum { COL_NEUTRAL=0, COL_GREEN, COL_BLUE, COL_WHITE } ColorClass;

static ColorClass prev_col = COL_NEUTRAL;


static ColorClass classify_color(int r, int g, int b) {

  // white region
  if (r > 160 && g > 160 && b > 140)
    return COL_WHITE;

  // blue region
  if (b > 120 && g > 120 && r < 80)
    return COL_BLUE;

  // green region
  // Your data: R≈92, G≈173, B≈115
  if (g > 120 && b < 150 && r < 150)
    return COL_GREEN;

  // neutral region
  return COL_NEUTRAL;
}

static const char *color_to_string(ColorClass c) {
  switch (c) {
    case COL_GREEN:  return "GREEN";
    case COL_BLUE:   return "BLUE";
    case COL_WHITE:  return "WHITE";
    default:         return "NEUTRAL";
  }
}


typedef enum { NEED_NONE=0, NEED_FOOD, NEED_WATER, NEED_COOL } Need;



// decide need of highest urgency
static Need select_dominant_need() {

  double max_need = hunger;
  Need best = NEED_FOOD;

  if (thirst > max_need) {
    max_need = thirst;
    best = NEED_WATER;
  }
  if (heat > max_need) {
    max_need = heat;
    best = NEED_COOL;
  }

  return best;
}

static Need prev_dominant_need = NEED_NONE;

static ColorClass need_to_patch(Need n) {
  switch (n) {
    case NEED_FOOD:   return COL_GREEN;
    case NEED_WATER:  return COL_BLUE;
    case NEED_COOL:   return COL_WHITE;
    default:          return COL_NEUTRAL;
  }
}


static int run_steps_for_need(Need dominant_need, double hunger, double thirst, double heat) {
  int steps = RUN_STEPS_DEFAULT; 

  // if urgent, go longer
  if (dominant_need == NEED_WATER  && thirst > 60.0) steps = RUN_STEPS_DEFAULT * 2;
  if (dominant_need == NEED_FOOD   && hunger > 60.0) steps = RUN_STEPS_DEFAULT * 2;
  if (dominant_need == NEED_COOL   && heat > 60.0)   steps = RUN_STEPS_DEFAULT * 2;

  return steps;
}


static int turn_steps_for_need(Need dominant_need, double hunger, double thirst, double heat) {
  int steps = TURN_STEPS_DEFAULT;

  if (dominant_need == NEED_WATER  && thirst > 60.0) steps = 10;
  if (dominant_need == NEED_FOOD   && hunger > 60.0) steps = 10;
  if (dominant_need == NEED_COOL   && heat > 60.0)   steps = 10;

  return steps;
}


int main() {
  initialize();
  printf("Motor max speed estimate: max_speed=%.2f\n", max_speed);

  printf("Controller started!\n");
  srand((unsigned int)time(NULL));
  
  while (wb_robot_step(time_step) != -1) {
    // 1. SENSE
    readIR(ir_values);

    cam_read_floor_rgb(&r, &g, &b);
    ColorClass col = classify_color(r, g, b);
   
    int predator_seen = 0;

    // --- Read predator messages (if any) ---
    if (receiver != 0) {
      while (wb_receiver_get_queue_length(receiver) > 0) {
        const char *msg = (const char *)wb_receiver_get_data(receiver);
    
        // Keep it simple: predator broadcasts "Red" or "PREDATOR"
        if (msg && (strcmp(msg, "Red") == 0 || strcmp(msg, "PREDATOR") == 0)) {
          predator_seen = 1;   // you can use this to trigger evade mode
          printf("RX: predator message = '%s'\n", msg);
        }
    
        wb_receiver_next_packet(receiver);
      }
    }


    printf("Detected: %s  (R=%d G=%d B=%d)\n", color_to_string(col), r, g, b);

        
    double frontIR = fmax(0.0, (ir_values[3] + ir_values[4]) / 2.0);
    double leftIR = fmax(0.0, ir_values[0]);
    double rightIR = fmax(0.0, ir_values[8]);
    
    
    bool edge_hit = (ir_values[0] > EDGE_THRESHOLD) || (ir_values[8] > EDGE_THRESHOLD) || (ir_values[3] > EDGE_THRESHOLD) || (ir_values[4] > EDGE_THRESHOLD);
    
    if (edge_hit) {
      edge_timer = EDGE_HOLD_STEPS;
      edge_turn_dir = (rand() % 2) ? 1 : -1; // randomize which way you spin away
    }

    
    //compute threat level
    double threat = fmax(frontIR, fmax(leftIR,rightIR));
    
    //if threat is high, refresh timer
    if(!edge_hit && threat > THREAT_THRESHOLD) {
      threat_timer = THREAT_HOLD_STEPS;
    } else if (threat_timer > 0) {
      threat_timer--;
    }
    
    // 2. UPDATE INTERNAL STATE
    energy -= energy_decay;
    hunger += 0.005;
    thirst += 0.0075;
    heat += 0.01;
    
    // patch effects
    if (col == COL_GREEN) {
      hunger -= 0.05;
    } else if (col == COL_BLUE) {
      thirst -= 0.075;
    } else if (col == COL_WHITE) {
      heat -= 0.1;
    } else { // NEUTRAL
      energy += recharge_rate;   // recharge on neutral
    }
    
    if (hunger < 0) hunger = 0;
    if (thirst < 0) thirst = 0;
    if (heat < 0) heat = 0;
    if (energy > 100.0) energy = 100.0;
    if (energy < 0) energy = 0.0;
  
    
    Need dominant_need = select_dominant_need();
    
    ColorClass target_patch = need_to_patch(dominant_need);
    
    // reset stride when dominant need changes
    if (dominant_need != prev_dominant_need) {
      roam_mode = ROAM_RUN;                       // go straight immediately
      roam_timer = RUN_STEPS_DEFAULT;             // big stride again 
      //reset turn direction for variety
      //roam_turn_dir = (rand() % 2) ? 1 : -1;
   
    
      printf("DOMINANT CHANGED -> reset roam (need %d -> %d), roam_timer=%d\n",
             prev_dominant_need, dominant_need, roam_timer);
    
      prev_dominant_need = dominant_need;
    }


    
    bool urgent = false;
    if (dominant_need == NEED_WATER  && thirst > 60.0) urgent = true;
    if (dominant_need == NEED_FOOD   && hunger > 60.0) urgent = true;
    if (dominant_need == NEED_COOL   && heat   > 60.0) urgent = true;
    
    

    // 3. BEHAVIOUR SELECTION
    double left_speed = 0.0;
    double right_speed = 0.0;
    bool behaviour_chosen = false;
    
    // (1a) EDGE AVOIDANCE (high priority)
    if (!behaviour_chosen && edge_timer > 0) {
      double turn_speed = 0.6 * max_speed;
      left_speed  =  edge_turn_dir * turn_speed;
      right_speed = -edge_turn_dir * turn_speed;
      edge_timer--;
      
    if (edge_timer == 0) {
      roam_turn_dir = (rand() % 2) ? 1 : -1;
    }

    
      // important: restart roaming after an edge escape
      roam_mode = ROAM_RUN;
      roam_timer = 0;
    
      behaviour_chosen = true;
      printf("EDGE ESCAPE (timer=%d)\n", edge_timer);
    }
    
    // (1b) EVADE MODE (subsumption override)
    if (predator_seen) {
      threat_timer = THREAT_HOLD_STEPS * 2; // stronger than obstacles
    }

    if (threat_timer > 0) {
      if (leftIR > rightIR) {
        left_speed  =  3.0;
        right_speed = -3.0;   // spin right
      } else {
        left_speed  = -3.0;
        right_speed =  3.0;   // spin left
      }
      
      if (frontIR < 50 && leftIR > 50 && rightIR > 50) {  // stuck in the corner
        left_speed  =  3.0;
        right_speed = 3.0;
      }
      if (frontIR > THREAT_THRESHOLD) {
        left_speed  = -4.0;
        right_speed =  4.0;
      }
      
      if (threat_timer == 1) {  // just about to end
        roam_turn_dir = (rand() % 2) ? 1 : -1;
        roam_timer = 0; // force new RUN phase
      }

      behaviour_chosen = true;
      printf("EVADE MODE (threat=%.1f, timer=%d)\n", threat, threat_timer);
    }
            
    // (2) NORMAL MODE
    if (!behaviour_chosen) {
    
      int run_steps  = run_steps_for_need(dominant_need, hunger, thirst, heat);
      int turn_steps = turn_steps_for_need(dominant_need, hunger, thirst, heat);
      
      // when urgent: go MUCH longer straight, keep turns short
        if (urgent) {
          run_steps  *= 0.5;
          turn_steps *= 0.1;  
        }
                              
      // Start a linger timer ONLY when we enter the target patch
      if (col == target_patch) {
         left_speed = 0.0;
         right_speed = 0.0;
         printf("LINGER (dominant patch)\n");
        } else {
        // ----- SEARCH PHASE (RUN -> SCAN -> TURN -> RUN) -----
        double run_speed  = 0.85 * max_speed;
        double turn_speed = 0.60 * max_speed;   // stronger = more obvious heading change
        
        // initialise on first entry
        if (roam_timer <= 0 && roam_mode == ROAM_RUN) {
          roam_timer = run_steps;
        }
        
        // ---------------- ROAM_RUN ----------------
        if (roam_mode == ROAM_RUN) {
          left_speed  = run_speed;
          right_speed = run_speed;
        
          roam_timer--;
          if (roam_timer <= 0) {
            // END OF RUN -> STOP & SCAN next
            roam_mode  = ROAM_SCAN;
            scan_timer = SCAN_STEPS_DEFAULT;
          }
        }
        
        // ---------------- ROAM_SCAN ----------------
        else if (roam_mode == ROAM_SCAN) {
          left_speed  = 0.0;
          right_speed = 0.0;
          scan_timer--;
        
          if (scan_timer <= 0) {
            // after scan -> random turn
            roam_mode     = ROAM_TURN;
            roam_turn_dir = (rand() % 2) ? 1 : -1;
        
            // randomise turn strength each cycle (prevents clockwise bias)
            turn_strength = 0.4 + ((double)rand() / RAND_MAX) * 0.6; // 0.4..1.0
        
            roam_timer = turn_steps;   // how long we turn
          }
        }
        
        // ---------------- ROAM_TURN ----------------
        else { // ROAM_TURN
          // pivot turn for a clear heading change
          double ts = turn_speed * turn_strength;
        
          left_speed  =  roam_turn_dir * ts;
          right_speed = -roam_turn_dir * ts;
        
          roam_timer--;
          if (roam_timer <= 0) {
            // after turning -> start a fresh long run
            roam_mode  = ROAM_RUN;
            roam_timer = run_steps;
          }
        }



      
        // ----- OBSTACLE AVOIDANCE OVERRIDE -----
        if (frontIR > 120.0) { left_speed = -0.6*max_speed; right_speed =  0.6*max_speed; roam_mode = ROAM_SCAN; scan_timer = SCAN_STEPS_DEFAULT; roam_timer = 0;}
        else if (leftIR > 120.0) { left_speed =  0.2*max_speed; right_speed = 0.7*max_speed; roam_mode = ROAM_SCAN; roam_mode = ROAM_SCAN; scan_timer = SCAN_STEPS_DEFAULT; roam_timer = 0;}
        else if (rightIR > 120.0){ left_speed =  0.7*max_speed; right_speed = 0.2*max_speed; roam_mode = ROAM_SCAN; roam_mode = ROAM_SCAN; scan_timer = SCAN_STEPS_DEFAULT; roam_timer = 0;}
      }
      
      prev_col = col;
    }

    // --- 4. ACT (debug prints + clamp + apply) ---
    if (left_speed >  max_speed) left_speed =  max_speed;
    if (left_speed < -max_speed) left_speed = -max_speed;
    if (right_speed >  max_speed) right_speed =  max_speed;
    if (right_speed < -max_speed) right_speed = -max_speed;
    
    printf("Cmd speeds: L=%.2f R=%.2f | max=%.2f\n", left_speed, right_speed, max_speed);
    printf("IR: front=%.1f left=%.1f right=%.1f | threat_timer=%d edge_timer=%d\n",
           frontIR, leftIR, rightIR, threat_timer, edge_timer);
    printf("State: col=%s dominant=%d target=%d roam_mode=%d roam_timer=%d \n", color_to_string(col), dominant_need, target_patch, roam_mode, roam_timer);
    printf("Needs: hunger=%.2f thirst=%.2f heat=%.2f energy=%.2f\n\n",
           hunger, thirst, heat, energy);
    
    move(left_speed, right_speed);

    }
  
  return 0;
}
