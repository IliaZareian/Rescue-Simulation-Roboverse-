//   main code

void roll_str();

#include <math.h>
#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/distance_sensor.h>
#include <webots/gps.h>
#include <webots/gyro.h>
#include <webots/position_sensor.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <webots/camera.h>
#include <string.h>
#include <webots/emitter.h>
#include <webots/receiver.h>
#include <time.h>
#include <webots/utils/ansi_codes.h>
#include <webots/lidar.h>
#include <webots/inertial_unit.h>

#define ANSI_COLOR_RED "\x1b[31m"
#define ANSI_COLOR_GREEN "\x1b[32m"
#define ANSI_COLOR_YELLOW "\x1b[33m"
#define ANSI_COLOR_BLUE "\x1b[34m"
#define ANSI_COLOR_MAGENTA "\x1b[35m"
#define ANSI_COLOR_CYAN "\x1b[36m"
#define ANSI_COLOR_GRAY "\x1b[37m"
#define ANSI_COLOR_BLACK "\x1b[38m"
#define ANSI_COLOR_RESET "\x1b[0m"

WbDeviceTag left_motor, right_motor;
WbDeviceTag left_enc, right_enc;
WbDeviceTag lidar;
WbDeviceTag gps;
WbDeviceTag gyro;
WbDeviceTag cameraL, cameraR, cameraF;
WbDeviceTag data_receiver;
WbDeviceTag imu;
#define MIN(i, j) (((i) < (j)) ? (i) : (j))
#define MAX(i, j) (((i) > (j)) ? (i) : (j))

#define DF lidar_update(256) // front
#define DB lidar_update(0)   // back

#define DL0 lidar_update(240) // For complete wall detection when with black hole
#define DL001 lidar_update(228)
#define DL1 lidar_update(224) // front left
#define DL102 lidar_update(202)
#define DL2 lidar_update(192) // 45 top left
#define DL203 lidar_update(182)
#define DL3 lidar_update(160) // top left
#define DL4 lidar_update(128) // left side
#define DL5 lidar_update(96)  // down left
#define DL6 lidar_update(64)  // 45 down left
#define DL7 lidar_update(32)  // back left

#define DR0 lidar_update(272) // For complete wall detection when with black hole
#define DR001 lidar_update(284)
#define DR1 lidar_update(288)   // front right
#define DR102 lidar_update(310) // Temp
#define DR2 lidar_update(320)   // 45 top right
#define DR203 lidar_update(330) // 45 top right
#define DR3 lidar_update(352)   // top right
#define DR4 lidar_update(384)   // right side
#define DR5 lidar_update(416)   // down right
#define DR6 lidar_update(448)   // 45 down right
#define DR7 lidar_update(480)   // back right

#define degree get_degree()

#define loop while (wb_robot_step(TIME_STEP) != -1)
#define TIME_STEP 16
#define LEFT 1
#define RIGHT 2
#define delay(a) wb_robot_step(a)
#define xs 100
#define ys 100
void read_gps();

int start_dis();
void go(double speed_left, double speed_right);
void way_finder();

char fm[200][200];
char mapS[200][200];

int x = xs, y = ys;
int gps_x_start, gps_y_start; // gps start
int gpsx, gpsy;
int gpsx_roll, gpsy_roll;
int xRoll, yRoll;
int A[200][200];
int B[200][200];
int x_end = 0;
int y_end = 0;
int printPriority = 2; // info: 1 For Essentials, 2 For more Stuff, 3 For everything
int ix, iy;
int minx = xs, miny = ys, maxx = xs, maxy = ys;
int magh_x, magh_y, magh_n;
int finish_interface;
int dvr_f = 0;
int timeh = 10;
int int_blue = 0;
int other_color = 0;
int vicData[200][200];
bool goingToStart = false;
int no = 0;
int minxMap = 200, maxxMap = 0, minyMap = 200, maxyMap = 0;
// int minxMapCounter, minyMapCounter;
float old_score = 0.0;
int whatsup = 0;
int start_time = 0, real_time = 0;
int turn_deg = 0;
int lack_counter = 0;
//
void fastest_way(int ix, int iy);
char dir_update();
#define dir dir_update()
unsigned int lidar_update(int deg);
void turnto(int destination);
int get_degree();
int A_minx = 200, A_miny = 200, A_maxx = 0, A_maxy = 0;

#include <components/imageNew.h>
#include <components/movementNew.h>

char dir_update()
{
  char out = 0;
  if (degree > -23 && degree <= 23)
    out = 1;
  else if (degree > 23 && degree <= 68)
    out = 5;
  else if (degree > 68 && degree <= 113)
    out = 2;
  if (degree > 113 && degree <= 158)
    out = 6;
  else if (degree > 158 || degree <= -158)
    out = 3;
  if (degree > -158 && degree <= -113)
    out = 7;
  else if (degree > -113 && degree <= -68)
    out = 4;
  if (degree > -68 && degree <= -23)
    out = 8;
  return out;
}

unsigned int lidar_update(int deg)
{
  int output = 0;
  int minimum = 4000;
  const float *lidar_values = NULL;
  lidar_values = wb_lidar_get_layer_range_image(lidar, 3);
  // if (deg == 256)
  // {
  //   for (int i = deg - 8; i < deg + 7; i++)
  //   {
  //     output = lidar_values[i] * 1000;
  //     if (output < 0)
  //     {
  //       output = 4000;
  //     }
  //     else if (output < minimum)
  //     {
  //       minimum = output;
  //     }
  //   }
  // }
  // else
  // {
  for (int i = deg - 5; i <= deg + 5; i++)
  {
    output = lidar_values[i] * 1000;
    if (output < 0)
    {
      output = 4000;
    }
    else if (output < minimum)
    {
      minimum = output;
    }
  }
  // }
  if (minimum > 4000)
    minimum = 4000;
  return minimum;
}

int wall_read(char desired_dir)
{
  int out = 1;
  if (dir == 1)
  {
    if (desired_dir == 1)
    {
      if (fm[x - 1][y - 2] == 0 && fm[x + 1][y - 2] == 0 && fm[x][y - 3] == 0 && fm[x][y - 2] == 0)
      {
        out = 0; // baz
      }
      else
        out = 1; // masdood
    }
    else if (desired_dir == 2)
    {
      if (fm[x - 1][y - 2] == 0 && fm[x - 2][y - 1] == 0 && fm[x - 3][y - 2] == 0 && fm[x - 2][y - 3] == 0 && fm[x - 2][y - 2] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
    else if (desired_dir == 3)
    {
      if (fm[x + 1][y - 2] == 0 && fm[x + 2][y - 1] == 0 && fm[x + 3][y - 2] == 0 && fm[x + 2][y - 3] == 0 && fm[x + 2][y - 2] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
    else if (desired_dir == 4)
    {
      if (fm[x - 2][y - 1] == 0 && fm[x - 2][y + 1] == 0 && fm[x - 3][y] == 0 && fm[x - 2][y] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
    else if (desired_dir == 5)
    {
      if (fm[x + 2][y - 1] == 0 && fm[x + 2][y + 1] == 0 && fm[x + 3][y] == 0 && fm[x + 2][y] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
    else if (desired_dir == 6)
    {
      if (fm[x - 2][y + 1] == 0 && fm[x - 1][y + 2] == 0 && fm[x - 2][y + 3] == 0 && fm[x - 3][y + 2] == 0 && fm[x - 2][y + 2] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
    else if (desired_dir == 7)
    {
      if (fm[x + 2][y + 1] == 0 && fm[x + 1][y + 2] == 0 && fm[x + 2][y + 3] == 0 && fm[x + 3][y + 2] == 0 && fm[x + 2][y + 2] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
    else if (desired_dir == 8)
    {
      if (fm[x - 1][y + 2] == 0 && fm[x + 1][y + 2] == 0 && fm[x][y + 3] == 0 && fm[x][y + 2] == 0)
      {
        out = 0; // baz
      }
      else
        out = 1; // masdood
    }
  }

  if (dir == 2)
  {
    if (desired_dir == 1)
    {
      if (fm[x + 2][y - 1] == 0 && fm[x + 2][y + 1] == 0 && fm[x + 3][y] == 0 && fm[x + 2][y] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
    else if (desired_dir == 2)
    {

      if (fm[x + 1][y - 2] == 0 && fm[x + 2][y - 1] == 0 && fm[x + 3][y - 2] == 0 && fm[x + 2][y - 3] == 0 && fm[x + 2][y - 2] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
    else if (desired_dir == 3)
    {
      if (fm[x + 2][y + 1] == 0 && fm[x + 1][y + 2] == 0 && fm[x + 2][y + 3] == 0 && fm[x + 3][y + 2] == 0 && fm[x + 2][y + 2] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
    else if (desired_dir == 4)
    {
      if (fm[x - 1][y - 2] == 0 && fm[x + 1][y - 2] == 0 && fm[x][y - 3] == 0 && fm[x][y - 1] == 0 && fm[x][y - 2] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
    else if (desired_dir == 5)
    {
      if (fm[x - 1][y + 2] == 0 && fm[x + 1][y + 2] == 0 && fm[x][y + 3] == 0 && fm[x][y + 2] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
    else if (desired_dir == 6)
    {
      if (fm[x - 1][y - 2] == 0 && fm[x - 2][y - 1] == 0 && fm[x - 3][y - 2] == 0 && fm[x - 2][y - 3] == 0 && fm[x - 2][y - 2] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
    else if (desired_dir == 7)
    {
      if (fm[x - 2][y + 1] == 0 && fm[x - 1][y + 2] == 0 && fm[x - 2][y + 3] == 0 && fm[x - 3][y + 2] == 0 && fm[x - 2][y + 2] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
    else if (desired_dir == 8)
    {
      if (fm[x - 2][y - 1] == 0 && fm[x - 2][y + 1] == 0 && fm[x - 3][y] == 0 && fm[x - 1][y] == 0 && fm[x - 2][y] == 0)
      {
        out = 0; // baz
      }
      else
        out = 1; // masdood
    }
  }

  if (dir == 3)
  {
    if (desired_dir == 1)
    {
      if (fm[x + 1][y + 2] == 0 && fm[x - 1][y + 2] == 0 && fm[x][y + 2] == 0 && fm[x][y + 3] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
    else if (desired_dir == 2)
    {
      if (fm[x + 2][y + 1] == 0 && fm[x + 1][y + 2] == 0 && fm[x + 2][y + 2] == 0 && fm[x + 3][y + 2] == 0 && fm[x + 2][y + 3] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
    else if (desired_dir == 3)
    {
      if (fm[x - 2][y + 1] == 0 && fm[x - 1][y + 2] == 0 && fm[x - 2][y + 2] == 0 && fm[x - 3][y + 2] == 0 && fm[x - 2][y + 3] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
    else if (desired_dir == 4)
    {
      if (fm[x + 2][y - 1] == 0 && fm[x + 2][y + 1] == 0 && fm[x + 2][y] == 0 && fm[x + 3][y] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
    else if (desired_dir == 5)
    {
      if (fm[x - 2][y - 1] == 0 && fm[x - 2][y + 1] == 0 && fm[x - 2][y] == 0 && fm[x - 3][y] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
    else if (desired_dir == 6)
    {
      if (fm[x + 1][y - 2] == 0 && fm[x + 2][y - 1] == 0 && fm[x + 2][y - 2] == 0 && fm[x + 2][y - 3] == 0 && fm[x + 3][y - 2] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
    else if (desired_dir == 7)
    {
      if (fm[x - 1][y - 2] == 0 && fm[x - 2][y - 1] == 0 && fm[x - 2][y - 2] == 0 && fm[x - 2][y - 3] == 0 && fm[x - 3][y - 2] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
    else if (desired_dir == 8)
    {
      if (fm[x - 1][y - 2] == 0 && fm[x + 1][y - 2] == 0 && fm[x][y - 2] == 0 && fm[x][y - 3] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
  }

  if (dir == 4)
  {
    if (desired_dir == 1)
    {
      if (fm[x - 2][y - 1] == 0 && fm[x - 2][y + 1] == 0 && fm[x - 2][y] == 0 && fm[x - 3][y] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
    else if (desired_dir == 2)
    {
      if (fm[x - 2][y + 1] == 0 && fm[x - 1][y + 2] == 0 && fm[x - 2][y + 2] == 0 && fm[x - 3][y + 2] == 0 && fm[x - 2][y + 3] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
    else if (desired_dir == 3)
    {
      if (fm[x - 1][y - 2] == 0 && fm[x - 2][y - 1] == 0 && fm[x - 2][y - 2] == 0 && fm[x - 2][y - 3] == 0 && fm[x - 3][y - 2] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
    else if (desired_dir == 4)
    {
      if (fm[x + 1][y + 2] == 0 && fm[x - 1][y + 2] == 0 && fm[x][y + 2] == 0 && fm[x][y + 3] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
    else if (desired_dir == 5)
    {
      if (fm[x - 1][y - 2] == 0 && fm[x + 1][y - 2] == 0 && fm[x][y - 2] == 0 && fm[x][y - 3] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
    else if (desired_dir == 6)
    {
      if (fm[x + 2][y + 1] == 0 && fm[x + 1][y + 2] == 0 && fm[x + 2][y + 2] == 0 && fm[x + 3][y + 2] == 0 && fm[x + 2][y + 3] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
    else if (desired_dir == 7)
    {
      if (fm[x + 1][y - 2] == 0 && fm[x + 2][y - 1] == 0 && fm[x + 2][y - 2] == 0 && fm[x + 2][y - 3] == 0 && fm[x + 3][y - 2] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
    else if (desired_dir == 8)
    {
      if (fm[x + 2][y - 1] == 0 && fm[x + 2][y + 1] == 0 && fm[x + 2][y] == 0 && fm[x + 3][y] == 0)
      {
        out = 0;
      }
      else
        out = 1;
    }
  }
  if (printPriority == 3)
    printf("dir=%d  desired dir=%d  out=%d  \n", dir, desired_dir, out);

  // if (dir == 1)
  //   printf("fm[x - 1][y - 2] == %d  && fm[x + 1][y -2] == %d  && fm[x ][y-2] == %d  \n", fm[x - 1][y - 2], fm[x + 1][y - 2], fm[x][y - 2]);
  // if (dir == 2)
  //   printf("fm[x + 2][y - 1] == %d  && fm[x + 2][y + 1] == %d  && fm[x + 2][y] == %d  \n", fm[x + 2][y - 1], fm[x + 2][y + 1], fm[x + 2][y]);
  return out;
}

void curve_set()
{
  if (dir == 1)
  {
    if (DF > 80 && DF < 91 && fm[x][y - 2] == 1) // in jadid ast (Map)
    {
      fm[x][y - 2] = 12;
    }
    if (DB > 80 && DB < 91 && fm[x][y + 2] == 1) // in jadid ast (Map)
    {
      fm[x][y + 2] = 12;
    }

    if (DL1 > 80 && DL1 < 91 && fm[x - 1][y - 2] == 1)
    {
      fm[x - 1][y - 2] = 12;
    }
    if (DL2 < 60 && fm[x - 2][y - 2] == 1)
    {
      fm[x - 2][y - 2] = 12;
    }
    if (DL3 > 80 && DL3 < 91 && fm[x - 2][y - 1] == 1)
    {
      fm[x - 2][y - 1] = 12;
    }
    if (DL4 > 80 && DL4 < 91 && fm[x - 2][y] == 1) // in jadid ast(Map)
    {
      fm[x - 2][y] = 12;
    }
    if (DL5 > 80 && DL5 < 91 && fm[x - 2][y + 1] == 1)
    {
      fm[x - 2][y + 1] = 12;
    }
    if (DL6 < 60 && fm[x - 2][y + 2] == 1)
    {
      fm[x - 2][y + 2] = 12;
    }
    if (DL7 > 80 && DL7 < 91 && fm[x - 1][y + 2] == 1)
    {
      fm[x - 1][y + 2] = 12;
    }

    if (DR1 > 80 && DR1 < 91 && fm[x + 1][y - 2] == 1)
    {
      fm[x + 1][y - 2] = 12;
    }
    if (DR2 < 60 && fm[x + 2][y - 2] == 1)
    {
      fm[x + 2][y - 2] = 12;
    }
    if (DR3 > 80 && DR3 < 91 && fm[x + 2][y - 1] == 1)
    {
      fm[x + 2][y - 1] = 12;
    }
    if (DR4 > 80 && DR4 < 91 && fm[x + 2][y] == 1) // in jadid ast (Map)
    {
      fm[x + 2][y] = 12;
    }
    if (DR5 > 80 && DR5 < 91 && fm[x + 2][y + 1] == 1)
    {
      fm[x + 2][y + 1] = 12;
    }
    if (DR6 < 60 && fm[x + 2][y + 2] == 1)
    {
      fm[x + 2][y + 2] = 12;
    }
    if (DR7 > 80 && DR7 < 91 && fm[x + 1][y + 2] == 1)
    {
      fm[x + 1][y + 2] = 12;
    }
  }

  if (dir == 2)
  {
    if (DF > 80 && DF < 91 && fm[x + 2][y] == 1) // in jadid ast (Map)
    {
      fm[x + 2][y] = 12;
    }
    if (DB > 80 && DB < 91 && fm[x - 2][y] == 1) // in jadid ast (Map)
    {
      fm[x - 2][y] = 12;
    }

    if (DL1 > 80 && DL1 < 91 && fm[x + 2][y - 1] == 1)
    {
      fm[x + 2][y - 1] = 12;
    }
    if (DL2 < 60 && fm[x + 2][y - 2] == 1)
    {
      fm[x + 2][y - 2] = 12;
    }
    if (DL3 > 80 && DL3 < 91 && fm[x + 1][y - 2] == 1)
    {
      fm[x + 1][y - 2] = 12;
    }
    if (DL4 > 80 && DL4 < 91 && fm[x][y - 2] == 1) // in jadid ast (Map)
    {
      fm[x][y - 2] = 12;
    }
    if (DL5 > 80 && DL5 < 91 && fm[x - 1][y - 2] == 1)
    {
      fm[x - 1][y - 2] = 12;
    }
    if (DL6 < 60 && fm[x - 2][y - 2] == 1)
    {
      fm[x - 2][y - 2] = 12;
    }
    if (DL7 > 80 && DL7 < 91 && fm[x - 2][y - 1] == 1)
    {
      fm[x - 2][y - 1] = 12;
    }

    if (DR1 > 80 && DR1 < 91 && fm[x + 2][y + 1] == 1)
    {
      fm[x + 2][y + 1] = 12;
    }
    if (DR2 < 60 && fm[x + 2][y + 2] == 1)
    {
      fm[x + 2][y + 2] = 12;
    }
    if (DR3 > 80 && DR3 < 91 && fm[x + 1][y + 2] == 1)
    {
      fm[x + 1][y + 2] = 12;
    }
    if (DR4 > 80 && DR4 < 91 && fm[x][y + 2] == 1) // in jadid ast (Map)
    {
      fm[x][y + 2] = 12;
    }
    if (DR5 > 80 && DR5 < 91 && fm[x - 1][y + 2] == 1)
    {
      fm[x - 1][y + 2] = 12;
    }
    if (DR6 < 60 && fm[x - 2][y + 2] == 1)
    {
      fm[x - 2][y + 2] = 12;
    }
    if (DR7 > 80 && DR7 < 91 && fm[x - 2][y + 1] == 1)
    {
      fm[x - 2][y + 1] = 12;
    }
  }

  if (dir == 3)
  {
    if (DF > 80 && DF < 91 && fm[x][y + 2] == 1) // in jadid ast (Map)
    {
      fm[x][y + 2] = 12;
    }
    if (DB > 80 && DB < 91 && fm[x][y - 2] == 1) // in jadid ast (Map)
    {
      fm[x][y - 2] = 12;
    }

    if (DL1 > 80 && DL1 < 91 && fm[x + 1][y + 2] == 1)
    {
      fm[x + 1][y + 2] = 12;
    }
    if (DL2 < 60 && fm[x + 2][y + 2] == 1)
    {
      fm[x + 2][y + 2] = 12;
    }
    if (DL3 > 80 && DL3 < 91 && fm[x + 2][y + 1] == 1)
    {
      fm[x + 2][y + 1] = 12;
    }
    if (DL4 > 80 && DL4 < 91 && fm[x + 2][y] == 1) // in jadid ast (Map)
    {
      fm[x + 2][y] = 12;
    }
    if (DL5 > 80 && DL5 < 91 && fm[x + 2][y - 1] == 1)
    {
      fm[x + 2][y - 1] = 12;
    }
    if (DL6 < 60 && fm[x + 2][y - 2] == 1)
    {
      fm[x + 2][y - 2] = 12;
    }
    if (DL7 > 80 && DL7 < 91 && fm[x + 1][y - 2] == 1)
    {
      fm[x + 1][y - 2] = 12;
    }

    if (DR1 > 80 && DR1 < 91 && fm[x - 1][y + 2] == 1)
    {
      fm[x - 1][y + 2] = 12;
    }
    if (DR2 < 60 && fm[x - 2][y + 2] == 1)
    {
      fm[x - 2][y + 2] = 12;
    }
    if (DR3 > 80 && DR3 < 91 && fm[x - 2][y + 1] == 1)
    {
      fm[x - 2][y + 1] = 12;
    }
    if (DR4 > 80 && DR4 < 91 && fm[x - 2][y] == 1) // in jadid ast (Map)
    {
      fm[x - 2][y] = 12;
    }
    if (DR5 > 80 && DR5 < 91 && fm[x - 2][y - 1] == 1)
    {
      fm[x - 2][y - 1] = 12;
    }
    if (DR6 < 60 && fm[x - 2][y - 2] == 1)
    {
      fm[x - 2][y - 2] = 12;
    }
    if (DR7 > 80 && DR7 < 91 && fm[x - 1][y - 2] == 1)
    {
      fm[x - 1][y - 2] = 12;
    }
  }

  if (dir == 4)
  {
    if (DF > 80 && DF < 91 && fm[x - 2][y] == 1) // in jadid ast (Map)
    {
      fm[x - 2][y] = 12;
    }
    if (DB > 80 && DB < 91 && fm[x + 2][y] == 1) // in jadid ast (Map)
    {
      fm[x + 2][y] = 12;
    }

    if (DL1 > 80 && DL1 < 91 && fm[x - 2][y + 1] == 1)
    {
      fm[x - 2][y + 1] = 12;
    }
    if (DL2 < 60 && fm[x - 2][y + 2] == 1)
    {
      fm[x - 2][y + 2] = 12;
    }
    if (DL3 > 80 && DL3 < 91 && fm[x - 1][y + 2] == 1)
    {
      fm[x - 1][y + 2] = 12;
    }
    if (DL4 > 80 && DL4 < 91 && fm[x][y + 2] == 1) // in jadid ast (Map)
    {
      fm[x][y + 2] = 12;
    }
    if (DL5 > 80 && DL5 < 91 && fm[x + 1][y + 2] == 1)
    {
      fm[x + 1][y + 2] = 12;
    }
    if (DL6 < 60 && fm[x + 2][y + 2] == 1)
    {
      fm[x + 2][y + 2] = 12;
    }
    if (DL7 > 80 && DL7 < 91 && fm[x + 2][y + 1] == 1)
    {
      fm[x + 2][y + 1] = 12;
    }

    if (DR1 > 80 && DR1 < 91 && fm[x - 2][y - 1] == 1)
    {
      fm[x - 2][y - 1] = 12;
    }
    if (DR2 < 60 && fm[x - 2][y - 2] == 1)
    {
      fm[x - 2][y - 2] = 12;
    }
    if (DR3 > 80 && DR3 < 91 && fm[x - 1][y - 2] == 1)
    {
      fm[x - 1][y - 2] = 12;
    }
    if (DR4 > 80 && DR4 < 91 && fm[x][y - 2] == 1) // in jadid ast (Map)
    {
      fm[x][y - 2] = 12;
    }
    if (DR5 > 80 && DR5 < 91 && fm[x + 1][y - 2] == 1)
    {
      fm[x + 1][y - 2] = 12;
    }
    if (DR6 < 60 && fm[x + 2][y - 2] == 1)
    {
      fm[x + 2][y - 2] = 12;
    }
    if (DR7 > 80 && DR7 < 91 && fm[x + 2][y - 1] == 1)
    {
      fm[x + 2][y - 1] = 12;
    }
  }
}

void wall_set()
{
  if (x % 2 == 0 && y % 2 == 0)
  {
    if (dir == 1)
    {
      if (DF < 85 && DL1 > 85 && DR1 > 85 && (fm[x][y - 2] == 0 || fm[x][y - 2] == 11))
      {
        fm[x][y - 2] = 1;
        fm[x][y - 3] = 1;
      }
      if (DF < 85 && (fm[x][y - 2] == 0 || fm[x][y - 2] == 11)) // in jadid ast (Map)
      {
        fm[x][y - 2] = 1;
      }
      if (DB < 85 && (fm[x][y + 2] == 0 || fm[x][y + 2] == 11)) // in jadid ast (Map)
      {
        fm[x][y + 2] = 1;
      }

      if (DL1 < 85 && (fm[x - 1][y - 2] == 0 || fm[x - 1][y - 2] == 11))
      {
        fm[x - 1][y - 2] = 1;
      }
      if (DL2 < 101 && DL2 > 60 && (fm[x - 2][y - 2] == 0 || fm[x - 2][y - 2] == 11))
      {
        fm[x - 2][y - 2] = 1;
      }

      if (DL3 < 85 && (fm[x - 2][y - 1] == 0 || fm[x - 2][y - 1] == 11))
      {
        fm[x - 2][y - 1] = 1;
      }
      if (DL4 < 85 && (fm[x - 2][y] == 0 || fm[x - 2][y] == 11)) // in jadid ast(Map)
      {
        fm[x - 2][y] = 1;
      }
      if (DL4 < 85 && DL3 > 85 && DL5 > 85 && (fm[x - 2][y] == 0 || fm[x - 2][y] == 11)) // age samte chap bala va chap paeen divar nabashe vali chap bashe
      {
        fm[x - 2][y] = 1;
        fm[x - 3][y] = 1;
      }
      if (DL5 < 85 && (fm[x - 2][y + 1] == 0 || fm[x - 2][y + 1] == 11))
      {
        fm[x - 2][y + 1] = 1;
      }
      if (DL6 < 101 && DL6 > 60 && (fm[x - 2][y + 2] == 0 || fm[x - 2][y + 2] == 11))
      {
        fm[x - 2][y + 2] = 1;
      }
      if (DL7 < 85 && (fm[x - 1][y + 2] == 0 || fm[x - 1][y + 2] == 11))
      {
        fm[x - 1][y + 2] = 1;
      }

      if (DR1 < 85 && (fm[x + 1][y - 2] == 0 || fm[x + 1][y - 2] == 11))
      {
        fm[x + 1][y - 2] = 1;
      }
      if (DR2 < 101 && DR2 > 60 && (fm[x + 2][y - 2] == 0 || fm[x + 2][y - 2] == 11))
      {
        fm[x + 2][y - 2] = 1;
      }

      if (DR3 < 85 && (fm[x + 2][y - 1] == 0 || fm[x + 2][y - 1] == 11))
      {
        fm[x + 2][y - 1] = 1;
      }
      if (DR4 < 85 && (fm[x + 2][y] == 0 || fm[x + 2][y] == 11)) // in jadid ast (Map)
      {
        fm[x + 2][y] = 1;
      }
      if (DR4 < 85 && DR3 > 85 && DR5 > 85 && (fm[x + 2][y] == 0 || fm[x + 2][y] == 11))
      {
        fm[x + 2][y] = 1;
        fm[x + 3][y] = 1;
      }
      if (DR5 < 85 && (fm[x + 2][y + 1] == 0 || fm[x + 2][y + 1] == 11))
      {
        fm[x + 2][y + 1] = 1;
      }
      if (DR6 < 101 && DR6 > 60 && (fm[x + 2][y + 2] == 0 || fm[x + 2][y + 2] == 11))
      {
        fm[x + 2][y + 2] = 1;
      }
      if (DR7 < 85 && (fm[x + 1][y + 2] == 0 || fm[x + 1][y + 2] == 11))
      {
        fm[x + 1][y + 2] = 1;
      }

      // { // Map 12
      //   if (DF > 85 && DL1 < 101 && DR1 < 101)
      //   {
      //     fm[x][y - 2] = 12;
      //   }
      //   if (DL1 > 85 && DF < 101 && DR1 < 101)
      //   {
      //     fm[x - 1][y - 2] = 12;
      //   }
      //   if (DR1 > 85 && DL1 < 101 && DF < 101)
      //   {
      //     fm[x + 1][y - 2] = 12;
      //   }
      //   if (DL4 > 85 && DL3 < 101 && DL5 < 101)
      //   {
      //     fm[x - 2][y] = 12;
      //   }
      //   if (DL5 > 85 && DL3 < 101 && DL4 < 101)
      //   {
      //     fm[x - 2][y] = 12;
      //   }
      //   if (DL3 > 85 && DL4 < 101 && DL5 < 101)
      //   {
      //     fm[x - 2][y] = 12;
      //   }
      //   if (DR4 > 85 && DR3 < 101 && DR5 < 101)
      //   {
      //     fm[x + 2][y] = 12;
      //   }
      //   if (DR5 > 85 && DR3 < 101 && DR4 < 101)
      //   {
      //     fm[x + 2][y + 1] = 12;
      //   }
      //   if (DR3 > 85 && DR5 < 101 && DR4 < 101)
      //   {
      //     fm[x + 2][y - 1] = 12;
      //   }
      // }
    }

    if (dir == 2)
    {
      if (DF < 85 && DL1 > 85 && DR1 > 85 && (fm[x + 2][y] == 0 || fm[x + 2][y] == 11))
      {
        fm[x + 2][y] = 1;
        fm[x + 3][y] = 1;
      }
      if (DF < 85 && (fm[x + 2][y] == 0 || fm[x + 2][y] == 11)) // in jadid ast (Map)
      {
        fm[x + 2][y] = 1;
      }
      if (DB < 85 && (fm[x - 2][y] == 0 || fm[x - 2][y] == 11)) // in jadid ast (Map)
      {
        fm[x - 2][y] = 1;
      }

      if (DL1 < 85 && (fm[x + 2][y - 1] == 0 || fm[x + 2][y - 1] == 11))
      {
        fm[x + 2][y - 1] = 1;
      }
      if (DL2 < 101 && DL2 > 60 && (fm[x + 2][y - 2] == 0 || fm[x + 2][y - 2] == 11))
      {
        fm[x + 2][y - 2] = 1;
      }
      if (DL3 < 85 && (fm[x + 1][y - 2] == 0 || fm[x + 1][y - 2] == 11))
      {
        fm[x + 1][y - 2] = 1;
      }
      if (DL4 < 85 && DL3 > 85 && DL5 > 85 && (fm[x][y - 2] == 0 || fm[x][y - 2] == 11)) // age samte chap bala va chap paeen divar nabashe vali chap bashe
      {
        fm[x][y - 2] = 1;
        fm[x][y - 3] = 1;
      }
      if (DL4 < 85 && (fm[x][y - 2] == 0 || fm[x][y - 2] == 11)) // in jadid ast (Map)
      {
        fm[x][y - 2] = 1;
      }
      if (DL5 < 85 && (fm[x - 1][y - 2] == 0 || fm[x - 1][y - 2] == 11))
      {
        fm[x - 1][y - 2] = 1;
      }
      if (DL6 < 101 && DL6 > 60 && (fm[x - 2][y - 2] == 0 || fm[x - 2][y - 2] == 11))
      {
        fm[x - 2][y - 2] = 1;
      }
      if (DL7 < 85 && (fm[x - 2][y - 1] == 0 || fm[x - 2][y - 1] == 11))
      {
        fm[x - 2][y - 1] = 1;
      }

      if (DR1 < 85 && (fm[x + 2][y + 1] == 0 || fm[x + 2][y + 1] == 11))
      {
        fm[x + 2][y + 1] = 1;
      }
      if (DR2 < 101 && DR2 > 60 && (fm[x + 2][y + 2] == 0 || fm[x + 2][y + 2] == 11))
      {
        fm[x + 2][y + 2] = 1;
      }

      if (DR3 < 85 && (fm[x + 1][y + 2] == 0 || fm[x + 1][y + 2] == 11))
      {
        fm[x + 1][y + 2] = 1;
      }
      if (DR4 < 85 && DR3 > 85 && DR5 > 85 && (fm[x][y + 2] == 0 || fm[x][y + 2] == 11))
      {
        fm[x][y + 2] = 1;
        fm[x][y + 3] = 1;
      }
      if (DR4 < 85 && (fm[x][y + 2] == 0 || fm[x][y + 2] == 11)) // in jadid ast (Map)
      {
        fm[x][y + 2] = 1;
      }
      if (DR5 < 85 && (fm[x - 1][y + 2] == 0 || fm[x - 1][y + 2] == 11))
      {
        fm[x - 1][y + 2] = 1;
      }
      if (DR6 < 101 && DR6 > 60 && (fm[x - 2][y + 2] == 0 || fm[x - 2][y + 2] == 11))
      {
        fm[x - 2][y + 2] = 1;
      }
      if (DR7 < 85 && (fm[x - 2][y + 1] == 0 || fm[x - 2][y + 1] == 11))
      {
        fm[x - 2][y + 1] = 1;
      }

      // { // Map 12
      //   if (DF > 85 && DL1 < 101 && DR1 < 101)
      //   {
      //     fm[x + 2][y] = 12;
      //   }
      //   if (DL1 > 85 && DF < 101 && DR1 < 101)
      //   {
      //     fm[x + 2][y - 1] = 12;
      //   }
      //   if (DR1 > 85 && DF < 101 && DL1 < 101)
      //   {
      //     fm[x + 2][y + 1] = 12;
      //   }
      //   if (DL4 < 85 && DL3 > 85 && DL5 > 85)
      //   {
      //     fm[x][y - 2] = 1;
      //     fm[x][y - 3] = 1;
      //   }
      //   if (DL4 > 85 && DL3 < 101 && DL5 < 101)
      //   {
      //     fm[x][y - 2] = 12;
      //   }
      //   if (DL5 > 85 && DL3 < 101 && DL4 < 101)
      //   {
      //     fm[x - 1][y - 2] = 12;
      //   }
      //   if (DL3 > 85 && DL4 < 101 && DL5 < 101)
      //   {
      //     fm[x + 1][y - 2] = 12;
      //   }
      //   if (DR4 > 85 && DR3 < 101 && DR5 < 101)
      //   {
      //     fm[x][y + 2] = 12;
      //   }
      //   if (DR5 > 85 && DR3 < 101 && DR4 < 101)
      //   {
      //     fm[x - 1][y + 2] = 12;
      //   }
      //   if (DR3 > 85 && DR4 < 101 && DR5 < 101)
      //   {
      //     fm[x + 1][y + 2] = 12;
      //   }
      // }
    }

    if (dir == 3)
    {
      if (DF < 85 && DL1 > 85 && DR1 > 85 && (fm[x][y + 2] == 0 || fm[x][y + 2] == 11))
      {
        fm[x][y + 2] = 1;
        fm[x][y + 3] = 1;
      }
      if (DF < 85 && (fm[x][y + 2] == 0 || fm[x][y + 2] == 11)) // in jadid ast (Map)
      {
        fm[x][y + 2] = 1;
      }
      if (DB < 85 && (fm[x][y - 2] == 0 || fm[x][y - 2] == 11)) // in jadid ast (Map)
      {
        fm[x][y - 2] = 1;
      }

      if (DL1 < 85 && (fm[x + 1][y + 2] == 0 || fm[x + 1][y + 2] == 11))
      {
        fm[x + 1][y + 2] = 1;
      }
      if (DL2 < 101 && DL2 > 60 && (fm[x + 2][y + 2] == 0 || fm[x + 2][y + 2] == 11))
      {
        fm[x + 2][y + 2] = 1;
      }
      if (DL3 < 85 && (fm[x + 2][y + 1] == 0 || fm[x + 2][y + 1] == 11))
      {
        fm[x + 2][y + 1] = 1;
      }
      if (DL4 < 85 && DL3 > 85 && DL5 > 85 && (fm[x + 2][y] == 0 || fm[x + 2][y] == 11)) // age samte chap bala va chap paeen divar nabashe vali chap bashe
      {
        fm[x + 2][y] = 1;
        fm[x + 3][y] = 1;
      }
      if (DL4 < 85 && (fm[x + 2][y] == 0 || fm[x + 2][y] == 11)) // in jadid ast (Map)
      {
        fm[x + 2][y] = 1;
      }
      if (DL5 < 85 && (fm[x + 2][y - 1] == 0 || fm[x + 2][y - 1] == 11))
      {
        fm[x + 2][y - 1] = 1;
      }
      if (DL6 < 101 && DL6 > 60 && (fm[x + 2][y - 2] == 0 || fm[x + 2][y - 2] == 11))
      {
        fm[x + 2][y - 2] = 1;
      }
      if (DL7 < 85 && (fm[x + 1][y - 2] == 0 || fm[x + 1][y - 2] == 11))
      {
        fm[x + 1][y - 2] = 1;
      }

      if (DR1 < 85 && (fm[x - 1][y + 2] == 0 || fm[x - 1][y + 2] == 11))
      {
        fm[x - 1][y + 2] = 1;
      }
      if (DR2 < 101 && DR2 > 60 && (fm[x - 2][y + 2] == 0 || fm[x - 2][y + 2] == 11))
      {
        fm[x - 2][y + 2] = 1;
      }

      if (DR3 < 85 && (fm[x - 2][y + 1] == 0 || fm[x - 2][y + 1] == 11))
      {
        fm[x - 2][y + 1] = 1;
      }
      if (DR4 < 85 && DR3 > 85 && DR5 > 85 && (fm[x - 2][y] == 0 || fm[x - 2][y] == 11))
      {
        fm[x - 2][y] = 1;
        fm[x - 3][y] = 1;
      }
      if (DR4 < 85 && (fm[x - 2][y] == 0 || fm[x - 2][y] == 11)) // in jadid ast (Map)
      {
        fm[x - 2][y] = 1;
      }
      if (DR5 < 85 && (fm[x - 2][y - 1] == 0 || fm[x - 2][y - 1] == 11))
      {
        fm[x - 2][y - 1] = 1;
      }
      if (DR6 < 101 && DR6 > 60 && (fm[x - 2][y - 2] == 0 || fm[x - 2][y - 2] == 11))
      {
        fm[x - 2][y - 2] = 1;
      }
      if (DR7 < 85 && (fm[x - 1][y - 2] == 0 || fm[x - 1][y - 2] == 11))
      {
        fm[x - 1][y - 2] = 1;
      }

      // { // Map 12
      //   if (DF > 85 && DL1 < 101 && DR1 < 101)
      //   {
      //     fm[x][y + 2] = 12;
      //   }
      //   if (DL1 > 85 && DF < 101 && DR1 < 101)
      //   {
      //     fm[x + 1][y + 2] = 12;
      //   }
      //   if (DR1 > 85 && DF < 101 && DL1 < 101)
      //   {
      //     fm[x - 1][y + 2] = 12;
      //   }
      //   if (DL4 > 85 && DL3 < 101 && DL5 < 101)
      //   {
      //     fm[x + 2][y] = 12;
      //   }
      //   if (DL5 > 85 && DL3 < 101 && DL4 < 101)
      //   {
      //     fm[x + 2][y - 1] = 12;
      //   }
      //   if (DL3 > 85 && DL4 < 101 && DL5 < 101)
      //   {
      //     fm[x + 2][y + 1] = 12;
      //   }
      //   if (DR4 > 85 && DR3 < 101 && DR5 < 101)
      //   {
      //     fm[x - 2][y] = 12;
      //   }
      //   if (DR5 > 85 && DR3 < 101 && DR4 < 101)
      //   {
      //     fm[x - 2][y - 1] = 12;
      //   }
      //   if (DR3 > 85 && DR4 < 101 && DR5 < 101)
      //   {
      //     fm[x - 2][y + 1] = 12;
      //   }
      // }
    }

    if (dir == 4)
    {
      if (DF < 85 && DL1 > 85 && DR1 > 85 && (fm[x - 2][y] == 0 || fm[x - 2][y] == 11))
      {
        fm[x - 2][y] = 1;
        fm[x - 3][y] = 1;
      }
      if (DF < 85 && (fm[x - 2][y] == 0 || fm[x - 2][y] == 11)) // in jadid ast (Map)
      {
        fm[x - 2][y] = 1;
      }
      if (DB < 85 && (fm[x + 2][y] == 0 || fm[x + 2][y] == 11)) // in jadid ast (Map)
      {
        fm[x + 2][y] = 1;
      }

      if (DL1 < 85 && (fm[x - 2][y + 1] == 0 || fm[x - 2][y + 1] == 11))
      {
        fm[x - 2][y + 1] = 1;
      }
      if (DL2 < 101 && DL2 > 60 && (fm[x - 2][y + 2] == 0 || fm[x - 2][y + 2] == 11))
      {
        fm[x - 2][y + 2] = 1;
      }
      if (DL3 < 85 && (fm[x - 1][y + 2] == 0 || fm[x - 1][y + 2] == 11))
      {
        fm[x - 1][y + 2] = 1;
      }
      if (DL4 < 85 && DL3 > 85 && DL5 > 85 && (fm[x][y + 2] == 0 || fm[x][y + 2] == 11)) // age samte chap bala va chap paeen divar nabashe vali chap bashe
      {
        fm[x][y + 2] = 1;
        fm[x][y + 3] = 1;
      }
      if (DL4 < 85 && (fm[x][y + 2] == 0 || fm[x][y + 2] == 11)) // in jadid ast (Map)
      {
        fm[x][y + 2] = 1;
      }
      if (DL5 < 85 && (fm[x + 1][y + 2] == 0 || fm[x + 1][y + 2] == 11))
      {
        fm[x + 1][y + 2] = 1;
      }
      if (DL6 < 101 && DL6 > 60 && (fm[x + 2][y + 2] == 0 || fm[x + 2][y + 2] == 11))
      {
        fm[x + 2][y + 2] = 1;
      }
      if (DL7 < 85 && (fm[x + 2][y + 1] == 0 || fm[x + 2][y + 1] == 11))
      {
        fm[x + 2][y + 1] = 1;
      }

      if (DR1 < 85 && (fm[x - 2][y - 1] == 0 || fm[x - 2][y - 1] == 11))
      {
        fm[x - 2][y - 1] = 1;
      }
      if (DR2 < 101 && DR2 > 60 && (fm[x - 2][y - 2] == 0 || fm[x - 2][y - 2] == 11))
      {
        fm[x - 2][y - 2] = 1;
      }

      if (DR3 < 85 && (fm[x - 1][y - 2] == 0 || fm[x - 1][y - 2] == 11))
      {
        fm[x - 1][y - 2] = 1;
      }
      if (DR4 < 85 && DR3 > 85 && DR5 > 85 && (fm[x][y - 2] == 0 || fm[x][y - 2] == 11))
      {
        fm[x][y - 2] = 1;
        fm[x][y - 3] = 1;
      }
      if (DR4 < 85 && (fm[x][y - 2] == 0 || fm[x][y - 2] == 11)) // in jadid ast (Map)
      {
        fm[x][y - 2] = 1;
      }
      if (DR5 < 85 && (fm[x + 1][y - 2] == 0 || fm[x + 1][y - 1] == 11))
      {
        fm[x + 1][y - 2] = 1;
      }
      if (DR6 < 101 && DR6 > 60 && (fm[x + 2][y - 2] == 0 || fm[x + 2][y - 2] == 11))
      {
        fm[x + 2][y - 2] = 1;
      }
      if (DR7 < 85 && (fm[x + 2][y - 1] == 0 || fm[x + 2][y - 1] == 11))
      {
        fm[x + 2][y - 1] = 1;
      }

      // { // Map 12
      //   if (DF > 85 && DL1 < 101 && DR1 < 101)
      //   {
      //     fm[x - 2][y] = 12;
      //   }
      //   if (DL1 > 85 && DF < 101 && DR1 < 101)
      //   {
      //     fm[x - 2][y + 1] = 12;
      //   }
      //   if (DR1 > 85 && DF < 101 && DL1 < 101)
      //   {
      //     fm[x - 2][y - 1] = 12;
      //   }
      //   if (DL4 < 85 && DL3 > 101 && DL5 > 101)
      //   {
      //     fm[x][y + 2] = 12;
      //   }
      //   if (DL5 > 85 && DL3 < 101 && DL4 < 101)
      //   {
      //     fm[x + 1][y - 2] = 12;
      //   }
      //   if (DL3 > 85 && DL4 < 101 && DL5 < 101)
      //   {
      //     fm[x - 1][y - 2] = 12;
      //   }
      //   if (DR4 > 85 && DR3 < 101 && DR5 < 101)
      //   {
      //     fm[x][y - 2] = 12;
      //   }
      //   if (DR5 > 85 && DR3 < 101 && DR4 < 101)
      //   {
      //     fm[x + 1][y - 2] = 12;
      //   }
      //   if (DR3 > 85 && DR4 < 101 && DR5 < 101)
      //   {
      //     fm[x - 1][y - 2] = 12;
      //   }
      // }
    }

    // curve_set();

    // for (int iy = minyMap; iy <= maxyMap; iy++)
    // {
    //   for (int ix = minxMap; ix <= maxxMap; ix++)
    //   {
    //     if (fm[ix - 2][iy] == 10 && fm[ix + 2][iy] == 10)
    //     {
    //       if ((fm[ix][iy - 2] == 0 || fm[ix][iy - 2] == 10) && (fm[ix][iy + 2] == 0 || fm[ix][iy + 2] == 10))
    //       {
    //         if (fm[ix][iy] != 10)
    //           fm[ix][iy] = 13;
    //       }
    //     }
    //     if (fm[ix][iy + 2] == 10 && fm[ix][iy - 2] == 10)
    //     {
    //       if ((fm[ix - 2][iy] == 0 || fm[ix - 2][iy] == 10) && (fm[ix + 2][iy] == 0 || fm[ix + 2][iy] == 10))
    //       {
    //         if (fm[ix][iy] != 10)
    //           fm[ix][iy] = 13;
    //       }
    //     }
    //   }
    // }

    fm[x][y] = 10;
  }

  else
  {
    if (dir == 1)
    {
      if (DF < 85 && (fm[x][y - 2] == 0 || fm[x][y - 2] == 11)) // in jadid ast (Map)
      {
        fm[x][y - 2] = 1;
      }
      if (DL4 < 85 && (fm[x - 2][y] == 0 || fm[x - 2][y] == 11)) // in jadid ast(Map)
      {
        fm[x - 2][y] = 1;
      }
      if (DR4 < 85 && (fm[x + 2][y] == 0 || fm[x + 2][y] == 11)) // in jadid ast (Map)
      {
        fm[x + 2][y] = 1;
      }
      if (DB < 85 && (fm[x][y + 2] == 0 || fm[x][y + 2] == 11)) // in jadid ast (Map)
      {
        fm[x][y + 2] = 1;
      }
    }
    if (dir == 2)
    {
      if (DF < 85 && (fm[x + 2][y] == 0 || fm[x + 2][y] == 11)) // in jadid ast (Map)
      {
        fm[x + 2][y] = 1;
      }
      if (DL4 < 85 && (fm[x][y - 2] == 0 || fm[x][y - 2] == 11)) // in jadid ast (Map)
      {
        fm[x][y - 2] = 1;
      }
      if (DR4 < 85 && (fm[x][y + 2] == 0 || fm[x][y + 2] == 11)) // in jadid ast (Map)
      {
        fm[x][y + 2] = 1;
      }
      if (DB < 85 && (fm[x - 2][y] == 0 || fm[x - 2][y] == 11)) // in jadid ast (Map)
      {
        fm[x - 2][y] = 1;
      }
    }
    if (dir == 3)
    {
      if (DF < 85 && (fm[x][y + 2] == 0 || fm[x][y + 2] == 11)) // in jadid ast (Map)
      {
        fm[x][y + 2] = 1;
      }
      if (DL4 < 85 && (fm[x + 2][y] == 0 || fm[x + 2][y] == 11)) // in jadid ast (Map)
      {
        fm[x + 2][y] = 1;
      }
      if (DR4 < 85 && (fm[x - 2][y] == 0 || fm[x - 2][y] == 11)) // in jadid ast (Map)
      {
        fm[x - 2][y] = 1;
      }
      if (DB < 85 && (fm[x][y - 2] == 0 || fm[x][y - 2] == 11)) // in jadid ast (Map)
      {
        fm[x][y - 2] = 1;
      }
    }
    if (dir == 4)
    {
      if (DF < 85 && (fm[x - 2][y] == 0 || fm[x - 2][y] == 11)) // in jadid ast (Map)
      {
        fm[x - 2][y] = 1;
      }
      if (DL4 < 85 && (fm[x][y + 2] == 0 || fm[x][y + 2] == 11)) // in jadid ast (Map)
      {
        fm[x][y + 2] = 1;
      }
      if (DR4 < 85 && (fm[x][y - 2] == 0 || fm[x][y - 2] == 11)) // in jadid ast (Map)
      {
        fm[x][y - 2] = 1;
      }
      if (DB < 85 && (fm[x + 2][y] == 0 || fm[x + 2][y] == 11)) // in jadid ast (Map)
      {
        fm[x + 2][y] = 1;
      }
    }
  }
}

void roll_back()
{
  if (x % 2 != 0 || y % 2 != 0)
  {
    if (printPriority == 2 || printPriority == 3)
    {
      printf("***********************Entering Roll_Back   \n");
      printf(" DL2=%3d    DL1=%3d     DF=%3d     DR1=%3d    DR2=%3d \n", DL2, DL1, DF, DR1, DR2);
      printf(" DL3=%3d                                      DR3=%3d \n", DL3, DR3);
      printf(" DL4=%3d                                      DR4=%3d \n", DL4, DR4);
      printf(" DL5=%3d                                      DR5=%3d \n", DL5, DR5);
      printf(" DL6=%3d    DL7=%3d     DB=%3d     DR7=%3d    DR6=%3d \n", DL6, DL7, DB, DR7, DR6);
      printf("whatsup= %d   \n", whatsup);
    }
    if (whatsup == 1 || whatsup == 4 || whatsup == 5 || whatsup == 8)
    {
      if (dir == 1 && x % 2 == 0 && (y - 1) % 2 == 0 && DF > 85 && DL1 > 85 && DR1 > 85 && (fm[x][y - 1] == 0 || fm[x][y - 1] == 10))
      {
        gpsy_roll = gpsy_roll - 60;
        roll_str(1);
      }
      else if (dir == 2 && (x + 1) % 2 == 0 && y % 2 == 0 && DF > 85 && DL1 > 85 && DR1 > 85 && (fm[x + 1][y] == 0 || fm[x + 1][y] == 10))
      {
        gpsx_roll = gpsx_roll + 60;
        roll_str(1);
      }
      else if (dir == 3 && x % 2 == 0 && (y + 1) % 2 == 0 && DF > 85 && DL1 > 85 && DR1 > 85 && (fm[x][y + 1] == 0 || fm[x][y + 1] == 10))
      {
        gpsy_roll = gpsy_roll - 60;
        roll_str(1);
      }
      else if (dir == 4 && (x - 1) % 2 == 0 && y % 2 == 0 && DF > 85 && DL1 > 85 && DR1 > 85 && (fm[x - 1][y] == 0 || fm[x - 1][y] == 10))
      {
        gpsx_roll = gpsx_roll - 60;
        roll_str(1);
      }
      else
      {
        if (dir == 1)
        {
          yRoll = yRoll - 2;
        }
        if (dir == 2)
        {
          xRoll = xRoll + 2;
        }
        if (dir == 3)
        {
          yRoll = yRoll + 2;
        }
        if (dir == 4)
        {
          xRoll = xRoll - 2;
        }
        fm[xRoll][yRoll] = 14;
        roll_str(-1);
      }
    }

    if (whatsup == 3 || whatsup == 6)
    {
      if (dir == 1 && x % 2 == 0 && (y - 1) % 2 == 0 && DF > 85 && DL1 > 85 && DR1 > 85 && (fm[x][y - 1] == 0 || fm[x][y - 1] == 10))
      {
        gpsy_roll = gpsy_roll - 60;
        roll_str(1);
      }
      else if (dir == 2 && (x + 1) % 2 == 0 && y % 2 == 0 && DF > 85 && DL1 > 85 && DR1 > 85 && (fm[x + 1][y] == 0 || fm[x + 1][y] == 10))
      {
        gpsx_roll = gpsx_roll + 60;
        roll_str(1);
      }
      else if (dir == 3 && x % 2 == 0 && (y + 1) % 2 == 0 && DF > 85 && DL1 > 85 && DR1 > 85 && (fm[x][y + 1] == 0 || fm[x][y + 1] == 10))
      {
        gpsy_roll = gpsy_roll + 60;
        roll_str(1);
      }
      else if (dir == 4 && (x - 1) % 2 == 0 && y % 2 == 0 && DF > 85 && DL1 > 85 && DR1 > 85 && (fm[x - 1][y] == 0 || fm[x - 1][y] == 10))
      {
        gpsx_roll = gpsx_roll - 60;
        roll_str(1);
      }

      else if (dir == 1 && (x - 1) % 2 == 0 && y % 2 == 0 && DL4 > 85 && DL3 > 85 && DL5 > 85 && (fm[x - 1][y] == 0 || fm[x - 1][y] == 10))
      {
        turn(-90);
        gpsx_roll = gpsx_roll - 60;
        roll_str(1);
      }
      else if (dir == 2 && x % 2 == 0 && (y - 1) % 2 == 0 && DL4 > 85 && DL3 > 85 && DL5 > 85 && (fm[x][y - 1] == 0 || fm[x][y - 1] == 10))
      {
        turn(-90);
        gpsy_roll = gpsy_roll - 60;
        roll_str(1);
      }
      else if (dir == 3 && (x + 1) % 2 == 0 && y % 2 == 0 && DL4 > 85 && DL3 > 85 && DL5 > 85 && (fm[x + 1][y] == 0 || fm[x + 1][y] == 10))
      {
        turn(-90);
        gpsx_roll = gpsx_roll + 60;
        roll_str(1);
      }
      else if (dir == 4 && x % 2 == 0 && (y + 1) % 2 == 0 && DL4 > 85 && DL3 > 85 && DL5 > 85 && (fm[x][y + 1] == 0 || fm[x][y + 1] == 10))
      {
        turn(-90);
        gpsy_roll = gpsy_roll + 60;
        roll_str(1);
      }

      else if (dir == 1 && (x + 1) % 2 == 0 && y % 2 == 0 && DR4 > 85 && DR3 > 85 && DR5 > 85 && (fm[x + 1][y] == 0 || fm[x + 1][y] == 10))
      {
        turn(90);
        gpsx_roll = gpsx_roll + 60;
        roll_str(1);
      }
      else if (dir == 2 && x % 2 == 0 && (y + 1) % 2 == 0 && DR4 > 85 && DR3 > 85 && DR5 > 85 && (fm[x][y + 1] == 0 || fm[x][y + 1] == 10))
      {
        turn(90);
        gpsy_roll = gpsy_roll + 60;
        roll_str(1);
      }
      else if (dir == 3 && (x - 1) % 2 == 0 && y % 2 == 0 && DR4 > 85 && DR3 > 85 && DR5 > 85 && (fm[x - 1][y] == 0 || fm[x - 1][y] == 10))
      {
        turn(90);
        gpsx_roll = gpsx_roll - 60;
        roll_str(1);
      }
      else if (dir == 4 && x % 2 == 0 && (y - 1) % 2 == 0 && DR4 > 85 && DR3 > 85 && DR5 > 85 && (fm[x][y - 1] == 0 || fm[x][y - 1] == 10))
      {
        turn(90);
        gpsy_roll = gpsy_roll - 60;
        roll_str(1);
      }

      else
      {
        turn(45);
        if (dir == 5)
        {
          xRoll = xRoll + 2;
          yRoll = yRoll - 2;
        }
        else if (dir == 6)
        {
          xRoll = xRoll + 2;
          yRoll = yRoll + 2;
        }
        else if (dir == 7)
        {
          xRoll = xRoll - 2;
          yRoll = yRoll + 2;
        }
        else if (dir == 8)
        {
          xRoll = xRoll - 2;
          yRoll = yRoll - 2;
        }
        fm[xRoll][yRoll] = 14;
        // for (int iy = minyMap; iy <= maxyMap; iy++)
        // {
        //   for (int ix = minxMap; ix <= maxxMap; ix++)
        //   {
        //     if (ix == x && iy == y)
        //       printf("%s %2d%s", ANSI_COLOR_GREEN, fm[ix][iy], ANSI_COLOR_RESET);
        //     else if (fm[ix][iy] == 0)
        //       printf("%s  .%s", ANSI_COLOR_GRAY, ANSI_COLOR_RESET);
        //     else
        //       printf(" %2d", fm[ix][iy]);
        //   }
        //   printf("\n");
        // }
        if (printPriority == 3)
          printf("ENTERING THE ELSE OF ROLL BACK     xRoll = %3d    yRoll = %3d \n", xRoll, yRoll);

        roll_str(-1);
        turn(-45);
      }
    }

    if (whatsup == 2 || whatsup == 7)
    {
      if (dir == 1 && x % 2 == 0 && (y - 1) % 2 == 0 && DF > 85 && (fm[x][y] == 0 || fm[x][y] == 10))
      {
        gpsy_roll = gpsy_roll - 60;
        roll_str(1);
      }
      else if (dir == 2 && (x + 1) % 2 == 0 && y % 2 == 0 && DF > 85 && (fm[x][y] == 0 || fm[x][y] == 10))
      {
        gpsx_roll = gpsx_roll + 60;
        roll_str(1);
      }
      else if (dir == 3 && x % 2 == 0 && (y + 1) % 2 == 0 && DF > 85 && (fm[x][y] == 0 || fm[x][y] == 10))
      {
        gpsy_roll = gpsy_roll + 60;
        roll_str(1);
      }
      else if (dir == 4 && (x - 1) % 2 == 0 && y % 2 == 0 && DF > 85 && (fm[x][y] == 0 || fm[x][y] == 10))
      {
        gpsx_roll = gpsx_roll + 60;
        roll_str(1);
      }

      else if (dir == 1 && (x - 1) % 2 == 0 && y % 2 == 0 && DL4 > 85 && DL3 > 85 && DL5 > 85 && (fm[x][y] == 0 || fm[x][y] == 10))
      {
        turn(-90);
        gpsx_roll = gpsx_roll - 60;
        roll_str(1);
      }
      else if (dir == 2 && x % 2 == 0 && (y - 1) % 2 == 0 && DL4 > 85 && DL3 > 85 && DL5 > 85 && (fm[x][y] == 0 || fm[x][y] == 10))
      {
        turn(-90);
        gpsy_roll = gpsy_roll - 60;
        roll_str(1);
      }
      else if (dir == 3 && (x + 1) % 2 == 0 && y % 2 == 0 && DL4 > 85 && DL3 > 85 && DL5 > 85 && (fm[x][y] == 0 || fm[x][y] == 10))
      {
        turn(-90);
        gpsx_roll = gpsx_roll + 60;
        roll_str(1);
      }
      else if (dir == 4 && x % 2 == 0 && (y + 1) % 2 == 0 && DL4 > 85 && DL3 > 85 && DL5 > 85 && (fm[x][y] == 0 || fm[x][y] == 10))
      {
        turn(-90);
        gpsy_roll = gpsy_roll + 60;
        roll_str(1);
      }

      else if (dir == 1 && (x + 1) % 2 == 0 && y % 2 == 0 && DR4 > 85 && DR3 > 85 && DR5 > 85 && (fm[x][y] == 0 || fm[x][y] == 10))
      {
        turn(90);
        gpsx_roll = gpsx_roll + 60;
        roll_str(1);
      }
      else if (dir == 2 && x % 2 == 0 && (y + 1) % 2 == 0 && DR4 > 85 && DR3 > 85 && DR5 > 85 && (fm[x][y] == 0 || fm[x][y] == 10))
      {
        turn(90);
        gpsy_roll = gpsy_roll + 60;
        roll_str(1);
      }
      else if (dir == 3 && (x - 1) % 2 == 0 && y % 2 == 0 && DR4 > 85 && DR3 > 85 && DR5 > 85 && (fm[x][y] == 0 || fm[x][y] == 10))
      {
        turn(90);
        gpsx_roll = gpsx_roll - 60;
        roll_str(1);
      }
      else if (dir == 4 && x % 2 == 0 && (y - 1) % 2 == 0 && DR4 > 85 && DR3 > 85 && DR5 > 85 && (fm[x][y] == 0 || fm[x][y] == 10))
      {
        turn(90);
        gpsy_roll = gpsy_roll - 60;
        roll_str(1);
      }
      else
      {
        turn(-45);
        if (dir == 5)
        {
          xRoll = xRoll + 2;
          yRoll = yRoll - 2;
        }
        else if (dir == 6)
        {
          xRoll = xRoll + 2;
          yRoll = yRoll + 2;
        }
        else if (dir == 7)
        {
          xRoll = xRoll - 2;
          yRoll = yRoll + 2;
        }
        else if (dir == 8)
        {
          xRoll = xRoll - 2;
          yRoll = yRoll - 2;
        }
        // printf("ENTERING THE ELSE OF ROLL BACK     xRoll = %3d    yRoll = %3d \n", xRoll, yRoll);
        fm[xRoll][yRoll] = 14;
        // for (int iy = minyMap; iy <= maxyMap; iy++)
        // {
        //   for (int ix = minxMap; ix <= maxxMap; ix++)
        //   {
        //     if (ix == x && iy == y)
        //       printf("%s %2d%s", ANSI_COLOR_GREEN, fm[ix][iy], ANSI_COLOR_RESET);
        //     else if (fm[ix][iy] == 0)
        //       printf("%s  .%s", ANSI_COLOR_GRAY, ANSI_COLOR_RESET);
        //     else
        //       printf(" %2d", fm[ix][iy]);
        //   }
        //   printf("\n");
        // }
        roll_str(-1);
        turn(45);
      }
    }
  }
}

void read_gps()
{
  const double *gps_values = wb_gps_get_values(gps);
  gpsx = gps_values[0] * 1000;
  gpsy = gps_values[2] * 1000;
}

void cnt_max_maps()
{
  if (x < minx)
    minx = x;
  if (x > maxx)
    maxx = x;
  if (y < miny)
    miny = y;
  if (y > maxy)
    maxy = y;

  // if (dir == 1)
  // {
  //   if (DL3 < 60)
  //   {
  //     fm[x - 2][y - 1] = 1;
  //   }
  //   if (DR3 < 60)
  //   {
  //     fm[x + 2][y - 1] = 1;
  //   }
  //   if (DL1 < 60 && DR1 < 60)
  //   {
  //     fm[x - 1][y - 2] = 1;
  //     fm[x + 1][y - 2] = 1;
  //   }
  // }
  // else if (dir == 2)
  // {
  //   if (DL3 < 60)
  //   {
  //     fm[x + 1][y - 2] = 1;
  //   }
  //   if (DR3 < 60)
  //   {
  //     fm[x + 1][y + 2] = 1;
  //   }
  //   if (DL1 < 60 && DR1 < 60)
  //   {
  //     fm[x + 2][y - 1] = 1;
  //     fm[x + 2][y + 1] = 1;
  //   }
  // }
  // else if (dir == 3)
  // {
  //   if (DL3 < 60)
  //   {
  //     fm[x + 2][y + 1] = 1;
  //   }
  //   if (DR3 < 60)
  //   {
  //     fm[x - 2][y + 1] = 1;
  //   }
  //   if (DL1 < 60 && DR1 < 60)
  //   {
  //     fm[x + 1][y + 2] = 1;
  //     fm[x - 1][y + 2] = 1;
  //   }
  // }
  // else if (dir == 4)
  // {
  //   if (DL3 < 60)
  //   {
  //     fm[x - 1][y + 2] = 1;
  //   }
  //   if (DR3 < 60)
  //   {
  //     fm[x - 1][y - 2] = 1;
  //   }
  //   if (DL1 < 60 && DR1 < 60)
  //   {
  //     fm[x - 2][y - 1] = 1;
  //     fm[x - 2][y + 1] = 1;
  //   }
  // }
}

int start_dis()
{
  for (int ix = 0; ix < 200; ix++) // 200 kardan B
  {
    for (int iy = 0; iy < 200; iy++)
    {
      B[ix][iy] = 200;
    }
  }
  B[x][y] = 0;

  for (int z = 0; z < 200; z++)
  {
    for (int ix = 0; ix < 200; ix += 2)
    {
      for (int iy = 0; iy < 200; iy += 2)
      {
        if (B[ix][iy] == z)
        {
          if (fm[ix - 2][iy - 1] == 0 && fm[ix - 2][iy + 1] == 0 && fm[ix - 3][iy] == 0 && (fm[ix - 2][iy] == 0 || fm[ix - 2][iy] == 10) && B[ix - 2][iy] == 200) // left
          {
            B[ix - 2][iy] = z + 1;
          }
          if (fm[ix + 1][iy - 2] == 0 && fm[ix + 2][iy - 1] == 0 && fm[ix + 2][iy - 3] == 0 && fm[ix + 3][iy - 2] == 0 && (fm[ix + 2][iy - 2] == 0 || fm[ix + 2][iy - 2] == 10) && B[ix + 2][iy - 2] == 200) // up-right
          {
            B[ix + 2][iy - 2] = z + 1;
          }
          if (fm[ix + 2][iy - 1] == 0 && fm[ix + 2][iy + 1] == 0 && fm[ix + 3][iy] == 0 && (fm[ix + 2][iy] == 0 || fm[ix + 2][iy] == 10) && B[ix + 2][iy] == 200) // right
          {
            B[ix + 2][iy] = z + 1;
          }
          if (fm[ix + 2][iy + 1] == 0 && fm[ix + 1][iy + 2] == 0 && fm[ix + 3][iy + 2] == 0 && fm[ix + 2][iy + 3] == 0 && (fm[ix + 2][iy + 2] == 0 || fm[ix + 2][iy + 2] == 10) && B[ix + 2][iy + 2] == 200) // down-right
          {
            B[ix + 2][iy + 2] = z + 1;
          }
          if (fm[ix + 1][iy - 2] == 0 && fm[ix - 1][iy - 2] == 0 && fm[ix][iy - 3] == 0 && (fm[ix][iy - 2] == 0 || fm[ix][iy - 2] == 10) && B[ix][iy - 2] == 200) // up
          {
            B[ix][iy - 2] = z + 1;
          }
          if (fm[ix - 2][iy + 1] == 0 && fm[ix - 1][iy + 2] == 0 && fm[ix - 3][iy + 2] == 0 && fm[ix - 2][iy + 3] == 0 && (fm[ix - 2][iy + 2] == 0 || fm[ix - 2][iy + 2] == 10) && B[ix - 2][iy + 2] == 200) // down-left
          {
            B[ix - 2][iy + 2] = z + 1;
          }
          if (fm[ix - 1][iy + 2] == 0 && fm[ix + 1][iy + 2] == 0 && fm[ix][iy + 3] == 0 && (fm[ix][iy + 2] == 0 || fm[ix][iy + 2] == 10) && B[ix][iy + 2] == 200) // down
          {
            B[ix][iy + 2] = z + 1;
          }
          if (fm[ix - 2][iy - 1] == 0 && fm[ix - 1][iy - 2] == 0 && fm[ix - 2][iy - 3] == 0 && fm[ix - 3][iy - 2] == 0 && (fm[ix - 2][iy - 2] == 0 || fm[ix - 2][iy - 2] == 10) && B[ix - 2][iy - 2] == 200) // up-left
          {
            B[ix - 2][iy - 2] = z + 1;
          }
        }
        if (B[100][100] != 200)
          break;
      }
      if (B[100][100] != 200)
        break;
    }
    if (B[100][100] != 200)
      break;
  }

  return B[100][100];
}

void way_finder()
{
  for (int ix = 0; ix < 200; ix++) // 200 kardan A
  {
    for (int iy = 0; iy < 200; iy++)
    {
      A[ix][iy] = 200;
    }
  }
  int n = 0;
  int break_enable = 0;
  x_end = x;
  y_end = y;
  A[x_end][y_end] = 0;

  for (n = 0; n < 200; n++)
  {
    for (int ix = 0; ix < 200; ix += 2)
    {
      for (int iy = 0; iy < 200; iy += 2)
      {
        if (A[ix][iy] == n && break_enable != 1)
        {
          if (fm[ix + 1][iy - 2] == 0 && fm[ix - 1][iy - 2] == 0 && fm[ix][iy - 3] == 0 && (fm[ix][iy - 2] == 0 || fm[ix][iy - 2] == 10) && A[ix][iy - 2] == 200) // up
          {
            // printf("entering wayfinder if5   \n");
            A[ix][iy - 2] = n + 1;
          }
          if (fm[ix - 2][iy - 1] == 0 && fm[ix - 2][iy + 1] == 0 && fm[ix - 3][iy] == 0 && (fm[ix - 2][iy] == 0 || fm[ix - 2][iy] == 10) && A[ix - 2][iy] == 200) // left
          {
            // printf("entering wayfinder if1   \n");
            A[ix - 2][iy] = n + 1;
          }
          if (fm[ix + 2][iy - 1] == 0 && fm[ix + 2][iy + 1] == 0 && fm[ix + 3][iy] == 0 && (fm[ix + 2][iy] == 0 || fm[ix + 2][iy] == 10) && A[ix + 2][iy] == 200) // right
          {
            // printf("entering wayfinder if3   \n");
            A[ix + 2][iy] = n + 1;
          }
          if (fm[ix + 1][iy - 2] == 0 && fm[ix + 2][iy - 1] == 0 && fm[ix + 2][iy - 3] == 0 && fm[ix + 3][iy - 2] == 0 && (fm[ix + 2][iy - 2] == 0 || fm[ix + 2][iy - 2] == 10) && A[ix + 2][iy - 2] == 200) // up-right
          {
            // printf("entering wayfinder if2   \n");
            A[ix + 2][iy - 2] = n + 1;
          }
          if (fm[ix - 2][iy - 1] == 0 && fm[ix - 1][iy - 2] == 0 && fm[ix - 2][iy - 3] == 0 && fm[ix - 3][iy - 2] == 0 && (fm[ix - 2][iy - 2] == 0 || fm[ix - 2][iy - 2] == 10) && A[ix - 2][iy - 2] == 200) // up-left
          {
            // printf("entering wayfinder if8   \n");
            A[ix - 2][iy - 2] = n + 1;
          }
          if (fm[ix + 2][iy + 1] == 0 && fm[ix + 1][iy + 2] == 0 && fm[ix + 3][iy + 2] == 0 && fm[ix + 2][iy + 3] == 0 && (fm[ix + 2][iy + 2] == 0 || fm[ix + 2][iy + 2] == 10) && A[ix + 2][iy + 2] == 200) // down-right
          {
            // printf("entering wayfinder if4   \n");
            A[ix + 2][iy + 2] = n + 1;
          }
          if (fm[ix - 2][iy + 1] == 0 && fm[ix - 1][iy + 2] == 0 && fm[ix - 3][iy + 2] == 0 && fm[ix - 2][iy + 3] == 0 && (fm[ix - 2][iy + 2] == 0 || fm[ix - 2][iy + 2] == 10) && A[ix - 2][iy + 2] == 200) // down-left
          {
            // printf("entering wayfinder if6   \n");
            A[ix - 2][iy + 2] = n + 1;
          }
          if (fm[ix - 1][iy + 2] == 0 && fm[ix + 1][iy + 2] == 0 && fm[ix][iy + 3] == 0 && (fm[ix][iy + 2] == 0 || fm[ix][iy + 2] == 10) && A[ix][iy + 2] == 200) // down
          {
            // printf("entering wayfinder if7   \n");
            A[ix][iy + 2] = n + 1;
          }
          if (fm[ix][iy] == 0) // yani yek khaneye jadid peyda kardim.
          {
            magh_x = ix;
            magh_y = iy;
            magh_n = n;

            if (printPriority == 3)
              printf("=========fastest_way(%3d,%3d) - Robot doesn't even know =========   \n", magh_x, magh_y);
            // delay(300);
            break_enable = 1;
            break;
          }
        }
      }
      if (break_enable == 1)
      {
        break;
      }
    }

    if (break_enable == 1)
    {
      // w[cx][cy] = a[cx][cy];
      break;
    }
  }

  if (n == 200)
  {
    magh_x = xs;
    magh_y = ys;
    fm[xs][ys] = 0;
    magh_n = A[xs][ys];
    if (printPriority == 3)
      printf("==================== going back to start tile ==================\n");
  }
  fastest_way(magh_x, magh_y);
}

void fastest_way(int ix, int iy) // faghat hesab kardan kotah tarin masir{{{fast ilia}}}
{
  if (printPriority == 3)
    printf("Im entering the fastest way[%3d][%3d]    going fast to (%3d , %3d) \n", x, y, ix, iy);

  for (int n = magh_n; n > 0; n--)
  {
    // printf("Im entering the FOR of fastest way   \n");

    if (fm[ix - 2][iy - 1] == 0 && fm[ix - 2][iy + 1] == 0 && fm[ix - 3][iy] == 0 && (fm[ix - 2][iy] == 0 || fm[ix - 2][iy] == 10) && A[ix - 2][iy] == n - 1) // left
    {
      // printf("Im entering the if1 of fastest way   \n");

      fm[ix - 2][iy] = 0;
      ix = ix - 2;
    }
    else if (fm[ix + 2][iy - 1] == 0 && fm[ix + 2][iy + 1] == 0 && fm[ix + 3][iy] == 0 && (fm[ix + 2][iy] == 0 || fm[ix + 2][iy] == 10) && A[ix + 2][iy] == n - 1) // right
    {
      // printf("Im entering the if2 of fastest way   \n");

      fm[ix + 2][iy] = 0;
      ix = ix + 2;
    }
    else if (fm[ix + 1][iy - 2] == 0 && fm[ix - 1][iy - 2] == 0 && fm[ix][iy - 3] == 0 && (fm[ix][iy - 2] == 0 || fm[ix][iy - 2] == 10) && A[ix][iy - 2] == n - 1) // up
    {
      // printf("Im entering the if3 of fastest way   \n");

      fm[ix][iy - 2] = 0;
      iy = iy - 2;
    }
    else if (fm[ix - 1][iy + 2] == 0 && fm[ix + 1][iy + 2] == 0 && fm[ix][iy + 3] == 0 && (fm[ix][iy + 2] == 0 || fm[ix][iy + 2] == 10) && A[ix][iy + 2] == n - 1) // down
    {
      // printf("Im entering the if1 of fastest way   \n");

      fm[ix][iy + 2] = 0;
      iy = iy + 2;
    }
    else if (fm[ix - 2][iy - 1] == 0 && fm[ix - 1][iy - 2] == 0 && fm[ix - 2][iy - 3] == 0 && fm[ix - 3][iy - 2] == 0 && A[ix - 2][iy - 2] == n - 1) // up-left
    {
      fm[ix - 2][iy - 2] = 0;
      ix = ix - 2;
      iy = iy - 2;
    }
    else if (fm[ix + 1][iy - 2] == 0 && fm[ix + 2][iy - 1] == 0 && fm[ix + 2][iy - 3] == 0 && fm[ix + 3][iy - 2] == 0 && A[ix + 2][iy - 2] == n - 1) // up-right
    {
      fm[ix + 2][iy - 2] = 0;
      ix = ix + 2;
      iy = iy - 2;
    }
    else if (fm[ix + 2][iy + 1] == 0 && fm[ix + 1][iy + 2] == 0 && fm[ix + 3][iy + 2] == 0 && fm[ix + 2][iy + 3] == 0 && A[ix + 2][iy + 2] == n - 1) // down-right
    {
      fm[ix + 2][iy + 2] = 0;
      ix = ix + 2;
      iy = iy + 2;
    }
    else if (fm[ix - 2][iy + 1] == 0 && fm[ix - 1][iy + 2] == 0 && fm[ix - 3][iy + 2] == 0 && fm[ix - 2][iy + 3] == 0 && A[ix - 2][iy + 2] == n - 1) // down-left
    {
      fm[ix - 2][iy + 2] = 0;
      ix = ix - 2;
      iy = iy + 2;
    }
  }

  for (int ix = 0; ix < 200; ix += 2)
  {
    for (int iy = 0; iy < 200; iy += 2)
    {
      if (A[ix][iy] != 200)
      {
        if (ix < A_minx)
          A_minx = ix;
        if (ix > A_maxx)
          A_maxx = ix;
        if (iy < A_miny)
          A_miny = iy;
        if (iy > A_maxy)
          A_maxy = iy;
      }
    }
  }
  // printf("Printing the cell numbers (routes)... [%3d][%3d]\n", x, y);
  // for (int my = A_miny - 1; my <= A_maxy + 1; my++)
  // {
  //   for (int mx = A_minx - 1; mx <= A_maxx + 1; mx++)
  //   {
  //     if (mx == x && my == y)
  //       printf("%s %4d%s", ANSI_COLOR_GREEN, A[mx][my], ANSI_COLOR_YELLOW);
  //     else if (A[mx][my] == 200)
  //       printf("%s   .%s", ANSI_COLOR_GRAY, ANSI_COLOR_YELLOW);
  //     else
  //       printf(" %4d", A[mx][my]);
  //   }
  //   printf(" \n");
  // }

  // printf("I've left the fastest way \n");
}

void time_g()
{
  WbDeviceTag data_emitter, data_receiver;

  data_emitter = wb_robot_get_device("emitter");
  data_receiver = wb_robot_get_device("receiver");

  wb_receiver_enable(data_receiver, TIME_STEP);

  char message[1] = {'G'}; // message = 'G' for game information
  // data_emitter.send(message, sizeof(message)); // Send out the message array. Note that the 2nd parameter must be the size of the message
  wb_emitter_send(data_emitter, message, sizeof(message));

  if (wb_receiver_get_queue_length(data_receiver) > 0)
  {                                                                 // If receiver queue is not empty
    const char *receivedData = wb_receiver_get_data(data_receiver); // Grab data as a string
    float score = 0.0;
    if (receivedData[0] == 'G')
    {
      memcpy(&score, receivedData + 4, 4); // Score stored in bytes 4 to 7
      memcpy(&timeh, receivedData + 8, 4); // Remaining time stored in bytes 8 to 11
      // cout << "Game Score: " << score << " Remaining time: " << time << endl;
      // printf("==== score = %f   x = %3d    y = %3d \n", score, x, y);
      // data_receiver->nextPacket(); // Discard the current data packet
      wb_receiver_next_packet(data_receiver);
    }

    // if (score == old_score + 20.0)
    // {
    //   if (dir == 1)
    //   {
    //     fm[x - 1][y - 1] = 4;
    //     fm[x + 1][y - 1] = 4;
    //     fm[x - 1][y - 3] = 4;
    //     fm[x + 1][y - 3] = 4;
    //   }
    //   else if (dir == 2)
    //   {
    //     fm[x + 1][y - 1] = 4;
    //     fm[x + 3][y + 1] = 4;
    //     fm[x + 3][y - 1] = 4;
    //     fm[x + 1][y + 1] = 4;
    //   }
    //   else if (dir == 3)
    //   {
    //     fm[x + 1][y + 1] = 4;
    //     fm[x - 1][y + 1] = 4;
    //     fm[x + 1][y + 3] = 4;
    //     fm[x - 1][y + 3] = 4;
    //   }
    //   else if (dir == 4)
    //   {
    //     fm[x - 1][y + 1] = 4;
    //     fm[x - 1][y - 1] = 4;
    //     fm[x - 3][y + 1] = 4;
    //     fm[x - 3][y - 1] = 4;
    //   }
    //   old_score = score;
    // }

    time_t t = time(NULL);
    struct tm tm = *localtime(&t);
    real_time = 600 - (((tm.tm_min * 60) + tm.tm_sec) - start_time);

    if (printPriority == 3)
      printf("  start_dis = %3d  timeh = %2d : %2d       real time = %2d : %2d    \n", start_dis(), timeh / 60, timeh % 60, real_time / 60, real_time % 60);
    if ((timeh <= start_dis() + 10) && x % 2 == 0 && y % 2 == 0)
    {

      if (printPriority == 3)
        printf("ENTERING THIS IF !@#$!@#$!@#$!@#$   \n");
      x_end = x;
      y_end = y;
      magh_x = 100;
      magh_y = 100;
      for (int ix = 0; ix < 200; ix++)
      {
        for (int iy = 0; iy < 200; iy++)
        {
          if (fm[ix][iy] == 0 && y % 2 == 0 && x % 2 == 0)
          {
            fm[ix][iy] = 10;
          }
        }
      }
      if (printPriority == 3)
        printf(" ** robot khune haro 10 kardo dare mire khune shoro   \n");
      fastest_way(xs, ys);
    }
  }
}

int lack_of_progress()
{
  if (wb_receiver_get_queue_length(data_receiver) > 0)
  {
    const char *receivedData1 = wb_receiver_get_data(data_receiver); // Grab data as a string

    if (receivedData1[0] == 'L')
    {
      lack_counter++;
      if (printPriority == 3)
        printf("I got a lack of progress  \n");
      read_gps();
      x = ((gpsx - gps_x_start + 15) / 30.001) + xs;
      y = ((gpsy - gps_y_start + 15) / 30.001) + ys;
      read_gps();

      wb_receiver_next_packet(data_receiver);
      return 1;
    }
  }
  return 0;
}

void robot_setup()
{

  gps = wb_robot_get_device("gps");
  wb_gps_enable(gps, TIME_STEP);

  gyro = wb_robot_get_device("gyro");
  wb_gyro_enable(gyro, TIME_STEP);

  imu = wb_robot_get_device("inertial_unit");
  wb_inertial_unit_enable(imu, TIME_STEP);

  left_motor = wb_robot_get_device("l_ motor");
  right_motor = wb_robot_get_device("r_ motor");

  left_enc = wb_robot_get_device("l_ sensor");
  right_enc = wb_robot_get_device("r_ sensor");

  cameraL = wb_robot_get_device("CL");
  cameraF = wb_robot_get_device("CF");
  cameraR = wb_robot_get_device("CR");

  wb_camera_enable(cameraL, TIME_STEP);
  wb_camera_enable(cameraF, TIME_STEP);
  wb_camera_enable(cameraR, TIME_STEP);

  lidar = wb_robot_get_device("lidar");
  wb_lidar_enable(lidar, TIME_STEP);
  wb_lidar_enable_point_cloud(lidar);

  data_receiver = wb_robot_get_device("receiver");
  wb_receiver_enable(data_receiver, TIME_STEP);

  wb_robot_step(TIME_STEP);

  go(0, 0);
  read_gps();
  gps_x_start = gpsx;
  gps_y_start = gpsy;
  // printf("start tile GPS values=(%4d , %4d)  dir = %d   \n", gps_x_start, gps_y_start, dir);
}

int get_degree()
{
  int out = 0;
  const double *rpy = wb_inertial_unit_get_roll_pitch_yaw(imu);
  out = rpy[2] * -57.296;
  return out;
  // printf("roll=%1.2f  pitch=%1.2f   yaw=%1.2f   \n", rpy[0], rpy[1], rpy[2] * 57.296);
}

void Map_make()
{
  // TODO: this must be changed, take mapS into the if of finish interface
  for (int ix = 0; ix < 200; ix++)
  {
    for (int iy = 0; iy < 200; iy++)
    {
      mapS[ix][iy] = fm[ix][iy];
    }
  }

  for (int ix = 0; ix < 200; ix++)
  {
    for (int iy = 0; iy < 200; iy++)
    {
      // if (mapS[ix][iy] == 11)
      // {
      //   if (mapS[ix + 1][iy] == 1 && mapS[ix - 1][iy] == 1)
      //     mapS[ix][iy] = 1;
      //   if (mapS[ix][iy + 1] == 1 && mapS[ix][iy - 1] == 1)
      //     mapS[ix][iy] = 1;
      //   if (mapS[ix - 1][iy] == 1 && mapS[ix][iy + 1] == 1 && ix % 2 == 0)
      //     mapS[ix][iy] = 1;
      //   if (mapS[ix + 1][iy] == 1 && mapS[ix][iy - 1] == 1 && ix % 2 == 0)
      //     mapS[ix][iy] = 1;
      //   if (mapS[ix - 1][iy] == 1 && mapS[ix][iy - 1] == 1 && ix % 2 == 0)
      //     mapS[ix][iy] = 1;
      //   if (mapS[ix + 1][iy] == 1 && mapS[ix][iy + 1] == 1 && ix % 2 == 0)
      //     mapS[ix][iy] = 1;
      // }
      if (mapS[ix][iy] == 10 || mapS[ix][iy] == 11 || mapS[ix][iy] == 12 || mapS[ix][iy] == 13 || mapS[ix][iy] == 14 || mapS[ix][iy] == 15)
        mapS[ix][iy] = 0;
    }
  }

  { // Start title
    mapS[xs - 1][ys - 1] = 5;
    mapS[xs - 1][ys + 1] = 5;
    mapS[xs + 1][ys + 1] = 5;
    mapS[xs + 1][ys - 1] = 5;
  }

  for (int ix = 0; ix < 200; ix++)
  {
    for (int iy = 0; iy < 200; iy++)
    {
      if (mapS[ix][iy] != 0)
      {
        // printf("Im in the mapS if \n");
        if (minxMap > ix)
        {
          minxMap = ix;
        }
        if (minyMap > iy)
        {
          minyMap = iy;
        }
        if (maxxMap < ix)
        {
          maxxMap = ix;
        }
        if (maxyMap < iy)
        {
          maxyMap = iy;
        }
      }
    }
  }

  if (printPriority == 3)
    printf("// printting Map make(mapS) \n");
  if (printPriority == 1 || printPriority == 2 || printPriority == 3)
  {

    for (int iy = minyMap; iy <= maxyMap; iy++)
    {
      for (int ix = minxMap; ix <= maxxMap; ix++)
      {
        if (mapS[ix][iy] == 0)
          printf("%s .%s", ANSI_COLOR_GRAY, ANSI_COLOR_RESET);
        else if (mapS[ix][iy] == 5 || mapS[ix][iy] == 9)
          printf("%s %d%s", ANSI_COLOR_GREEN, mapS[ix][iy], ANSI_COLOR_RESET);
        else if (mapS[ix][iy] == 2)
          printf("%s %d%s", ANSI_COLOR_BLACK, mapS[ix][iy], ANSI_COLOR_RESET);
        else if (mapS[ix][iy] == 7)
          printf("%s %d%s", ANSI_COLOR_MAGENTA, mapS[ix][iy], ANSI_COLOR_RESET);
        else if (mapS[ix][iy] == 8)
          printf("%s %d%s", ANSI_COLOR_RED, mapS[ix][iy], ANSI_COLOR_RESET);
        else if (mapS[ix][iy] == 3)
          printf("%s %d%s", ANSI_COLOR_YELLOW, mapS[ix][iy], ANSI_COLOR_RESET);
        else if (mapS[ix][iy] == 4)
          printf("%s %d%s", ANSI_COLOR_GRAY, mapS[ix][iy], ANSI_COLOR_RESET);
        else if (mapS[ix][iy] == 6 || mapS[ix][iy] == 1)
          printf("%s %d%s", ANSI_COLOR_BLUE, mapS[ix][iy], ANSI_COLOR_RESET);
        else
          printf("%s %c%s", ANSI_COLOR_BLUE, mapS[ix][iy], ANSI_COLOR_RESET);
      }
      printf("\n");
    }
  }
}

int Map_send()
{
  WbDeviceTag data_emitter;
  data_emitter = wb_robot_get_device("emitter");

  int width = maxxMap - minxMap + 1;
  int height = maxyMap - minyMap + 1;

  int num = 0;
  int length = 0;

  char flattened[40000] = "";

  for (int i = minyMap; i <= maxyMap; i++)
  {
    for (int j = minxMap; j <= maxxMap; j++)
    {
      if (mapS[j][i] < 10)
        flattened[num] = mapS[j][i] + 48;
      else
        flattened[num] = mapS[j][i];
      flattened[num + 1] = ',';
      num += 2;
      length += 2;
    }
  }

  flattened[length - 1] = '\0'; // Remove the last unnecessary comma

  // printf("length = %d  \n", length);
  // for (int i = 0; i < length; i++)
  //   printf("%c", flattened[i]);
  // printf("\n");

  char message[8 + length];

  memcpy(message, &height, sizeof(width));

  memcpy(&message[4], &width, sizeof(height));
  memcpy(&message[8], flattened, length);

  wb_emitter_send(data_emitter, message, length + 8); // Send map data
  // wb_emitter_send(data_emitter, message, sizeof(message)); // Send map data

  char msg;
  msg = 'M';
  wb_emitter_send(data_emitter, &msg, 1);

  msg = 'E'; // Send an Exit message to get Map Bonus
  wb_emitter_send(data_emitter, &msg, 1);

  wb_robot_cleanup();
  return 0;
}

int main(int argc, char **argv)
{
  int way_finder_cnt = 0;
  wb_robot_init();
  robot_setup();

  // printf("   DL3 = %3d      DL5 = %3d     \n", DL3, DL5);
  wall_set();

  // printf("start tile GPS values=(%4d , %4d)  dir = %d   \n", gps_x_start, gps_y_start, dir);

  time_t t = time(NULL);
  struct tm tm = *localtime(&t);
  start_time = (tm.tm_min * 60) + tm.tm_sec;

  fm[x][y] = 10;
  c_hole(1);
  cnt_max_maps();
  wb_robot_step(TIME_STEP * 2);

  // printf(" x = %3d   y = %3d  gpsx = %5d    gpsy = %5d    gpsxs  =  %5d     gpsys = %5d    \n", x, y, gpsx, gpsy, gps_x_start, gps_y_start);

  loop
  {
    for (int ix = 0; ix < 200; ix++)
    {
      for (int iy = 0; iy < 200; iy++)
      {
        if ((ix % 2 != 0 || iy % 2 != 0) && fm[ix][iy] == 10)
        {
          fm[ix][iy] = 0;
        }
        if (fm[ix][iy] == 10)
        {
          fm[ix][iy + 1] = 0;
          fm[ix][iy - 1] = 0;
          fm[ix + 1][iy] = 0;
          fm[ix - 1][iy] = 0;

          if (fm[ix - 1][iy - 1] == 1)
            fm[ix - 1][iy - 1] = 0;
          if (fm[ix - 1][iy + 1] == 1)
            fm[ix - 1][iy + 1] = 0;
          if (fm[ix + 1][iy - 1] == 1)
            fm[ix + 1][iy - 1] = 0;
          if (fm[ix + 1][iy + 1] == 1)
            fm[ix + 1][iy + 1] = 0;
        }
      }
    }

    if (x % 2 == 0 && y % 2 == 0) //&& (DR1 <= 45 || DL1 <= 45 || DF < 45)
    {
      read_gps();
      gpsx_roll = gpsx;
      gpsy_roll = gpsy;
      xRoll = ((gpsx_roll - gps_x_start + 15) / 30.001) + xs;
      yRoll = ((gpsy_roll - gps_y_start + 15) / 30.001) + ys;
      if (printPriority == 3)
        printf("xRoll (just set): %3d    yRoll (just set): %3d\n", xRoll, yRoll);
    }

    dir_update();
    if (dir > 4)
    {
      turn(45);
    }

    if (wall_read(1) == 0 && x % 2 == 0 && y % 2 == 0) // front
    {
      whatsup = 1;
      colors();
      stright();
      way_finder_cnt = 0;
    }
    else if (wall_read(4) == 0 && x % 2 == 0 && y % 2 == 0) // left
    {
      whatsup = 4;
      turn(-90);
      colors();
      stright();
      way_finder_cnt = 0;
    }
    else if (wall_read(5) == 0 && x % 2 == 0 && y % 2 == 0) // right
    {
      // printf("wall_read= right  \n");
      whatsup = 5;
      turn(90);
      colors();
      stright();
      way_finder_cnt = 0;
    }
    else if (wall_read(3) == 0 && x % 2 == 0 && y % 2 == 0) // front right
    {
      whatsup = 3;
      colors();
      turn(45);
      stright();
      turn(-45);
      way_finder_cnt = 0;
    }
    else if (wall_read(2) == 0 && x % 2 == 0 && y % 2 == 0) // front left
    {
      whatsup = 2;
      colors();
      turn(-45);
      stright();
      turn(45);
      way_finder_cnt = 0;
    }
    else if (wall_read(6) == 0 && x % 2 == 0 && y % 2 == 0) // back left
    {
      whatsup = 6;
      colors();
      turn(-90);
      turn(-90);
      if (c_hole(1) == 0)
      {
        turn(45);

        stright();
        turn(-45);
      }
      way_finder_cnt = 0;
    }
    else if (wall_read(7) == 0 && x % 2 == 0 && y % 2 == 0) // back right
    {
      whatsup = 7;
      colors();
      turn(90);
      turn(90);
      if (c_hole(1) == 0)
      {
        turn(-45);
        stright();
        turn(45);
      }
      way_finder_cnt = 0;
    }
    else if (wall_read(8) == 0 && x % 2 == 0 && y % 2 == 0) // back
    {
      whatsup = 8;
      turn(90);
      colors();
      turn(90);
      colors();
      stright();
    }
    else
    {
      go(0, 0);
      roll_back();
      // printf("way finder started   \n");
      if (x % 2 == 0 && y % 2 == 0)
      {
        way_finder();
        if (way_finder_cnt++ > 5)
        {
          // printf("something went wrong  \n");
          delay(1000);
        }
      }
    }

    c_hole(1);
    wall_set();
    cnt_max_maps();

    if (finish_interface == 1)
    {
      // printf("ENTERING FINISH INTERFACE *BEFORE* MAP SEND   \n");
      Map_make();
      Map_send();
      // printf("ENTERING FINISH INTERFACE *AFTER* MAP SEND   \n");
      break;
    }

    // for (int ix = 0; ix < 200; ix++)
    // {
    //   for (int iy = 0; iy < 200; iy++)
    //   {
    //     if (fm[ix][iy] == 0)
    //     {
    //       if (fm[ix + 2][iy] == 10 && fm[ix - 2][iy] == 10)
    //       if (fm[ix][iy + 2] == 10 && fm[ix][iy - 2] == 10)
    //       if (fm[ix - 2][iy] == 10 && fm[ix][iy + 2] == 10)
    //       if (fm[ix + 2][iy] == 10 && fm[ix][iy - 2] == 10)
    //       if (fm[ix - 2][iy] == 10 && fm[ix][iy - 2] == 10)
    //       if (fm[ix + 2][iy] == 10 && fm[ix][iy + 2] == 10)
    //     }
    //   }
    // }

    // fm[x][y] = 10;

    // Prints
    {
      if (printPriority == 1 || printPriority == 2 || printPriority == 3)
      {

        printf("%s                                              \n", ANSI_COLOR_GREEN);
        printf(" DL2=%3d  DL102=%3d  DL1=%3d   DL0 = %3d  DF=%3d   DR0 =%3d   DR1=%3d  DR102=%3d  DR2=%3d \n", DL2, DL102, DL1, DL0, DF, DR0, DR1, DR102, DR2);
        printf(" DL3=%3d                                                                          DR3=%3d \n", DL3, DR3);
        printf(" DL4=%3d                                                                          DR4=%3d \n", DL4, DR4);
        printf(" DL5=%3d                                                                          DR5=%3d \n", DL5, DR5);
        printf(" DL6=%3d    DL7=%3d                       DB=%3d                       DR7=%3d    DR6=%3d \n", DL6, DL7, DB, DR7, DR6);

        printf("   \n");
        printf("   \n");
        printf("(%3d,%3d)=%3d   dir=%d     magh_x=(%3d,%2d)   \n", x, y, fm[x][y], dir, magh_x, magh_y);
        printf(" maxx=%4d     minx=%4d     maxy=%4d      miny=%4d      \n", maxx, minx, maxy, miny);
        printf("                                                                 %s\n", ANSI_COLOR_RESET);
        printf("printting FM memory from (%3d,%3d) \n", x, y);
      }
      if (printPriority == 1 || printPriority == 2 || printPriority == 3)
      {
        for (int iy = minyMap; iy <= maxyMap; iy++)
        {
          for (int ix = minxMap; ix <= maxxMap; ix++)
          {
            if (ix == x && iy == y)
              printf("%s %2d%s", ANSI_COLOR_GREEN, fm[ix][iy], ANSI_COLOR_RESET);
            else if (fm[ix][iy] == 0)
              printf("%s  .%s", ANSI_COLOR_GRAY, ANSI_COLOR_RESET);
            else
              printf(" %2d", fm[ix][iy]);
          }
          printf("\n");
        }
      }

      // // 50, 50
      // for (int iy = 100; iy > minyMap; iy = iy - 2)
      // {
      //   minyMapCounter++;
      // }
      // for (int ix = 100; ix > minxMap; ix = ix - 2)
      // {
      //   minxMapCounter++;
      // }

      // if ((maxxMap - 100) + minxMapCounter > 100)
      // {
      //   printf("small mode activated \n");
      //   for (int iy = y - 20; iy <= y + 20; iy++)
      //   {
      //     for (int ix = x - 20; ix <= x + 20; ix++)
      //     {
      //       if (ix == x && iy == y)
      //         printf("%s %2d%s", ANSI_COLOR_GREEN, fm[ix][iy], ANSI_COLOR_RESET);
      //       else if (fm[ix][iy] == 0)
      //         printf("%s  .%s", ANSI_COLOR_GRAY, ANSI_COLOR_RESET);
      //       else
      //         printf(" %2d", fm[ix][iy]);
      //     }
      //     printf("\n");
      //   }
      // }

      if (printPriority == 1 || printPriority == 2 || printPriority == 3)
      {
        printf("Printing the cell numbers (A[%3d][%3d] -> routes)...\n", x, y);
        for (int my = minyMap - 1; my <= maxyMap + 1; my++)
        {
          for (int mx = minxMap - 1; mx <= maxxMap + 1; mx++)
          {
            if (mx == x && my == y)
              printf("%s %4d%s", ANSI_COLOR_GREEN, A[mx][my], ANSI_COLOR_YELLOW);
            else if (A[mx][my] == 200)
              printf("%s   .%s", ANSI_COLOR_GRAY, ANSI_COLOR_YELLOW);
            else
              printf(" %4d", A[mx][my]);
          }
          printf(" \n");
        }
      }

      Map_make();
    }
    // p_modes();
    // printf("start dst %d \n", start_dis());
  }
  wb_robot_cleanup();
  return 0;
}
