void time_g();
void wall_7();
void color_b_sensor();
void go(double speed_left, double speed_right)
{
  // speed_left=-speed_left;
  // speed_right=-speed_right;

  if (speed_right > 100)
  {
    speed_right = 100;
  }
  if (speed_left > 100)
  {
    speed_left = 100;
  }
  if (speed_right < (-100))
  {
    speed_right = (-100);
  }
  if (speed_left < (-100))
  {
    speed_left = (-100);
  }
  // if (color_map() == YELLOW)
  // {

  //   speed_right = speed_right * (6.28) / (500);
  //   speed_left = speed_left * (6.28) / (500);
  // }
  // else
  // {
  speed_right = speed_right * (6.28) / (100);
  speed_left = speed_left * (6.28) / (100);
  // }
  wb_motor_set_position(left_motor, INFINITY);
  wb_motor_set_position(right_motor, INFINITY);
  wb_motor_set_velocity(left_motor, speed_left);
  wb_motor_set_velocity(right_motor, speed_right);
}

void turn(int direction)
{
  if (dir == 1)
  {
    turnto(direction);
  }
  else if (dir == 2)
  {
    turnto(direction + 90);
  }
  else if (dir == 3)
  {
    turnto(direction + 180);
  }
  else if (dir == 4)
  {
    turnto(direction + 270);
  }
}

void turnto(int destination)
{
  int err = 0, speed = 0;
  if (destination > 180)
  {
    destination -= 360;
  }
  if (destination <= -180)
  {
    destination += 360;
  }
  if (destination == 180 || destination == -180)
  {
    destination = 179;
  }
  loop
  {
    err = degree - destination;
    // printf("degree=%d  err=%d \n", degree, err);
    if (abs(err) > 10)
      speed = 100;
    else
      speed = 20;
    if (abs(err) < 180)
    {
      if (err >= 1)
      {
        go(-speed, speed);
      }
      else if (err <= -1)
      {
        go(speed, -speed);
      }
      else
      {
        go(0, 0);
        break;
      }
    }
    else
    {
      if (err >= 1)
      {
        go(speed, -speed);
      }
      else if (err <= -1)
      {
        go(-speed, speed);
      }
      else
      {
        go(0, 0);
        break;
      }
    }
  }
}

void vari_updater()
{
  read_gps();
  x = ((gpsx - gps_x_start + 15) / 30.001) + xs;
  y = ((gpsy - gps_y_start + 15) / 30.001) + ys;
  read_gps();
}

void stright()
{
  int err = 0;
  int gpsx0 = gps_x_start + (x - xs) * 30;
  int gpsy0 = gps_y_start + (y - ys) * 30;
  // int gpsx_t1 = 0;
  // int gpsy_t1 = 0;
  // int time = 0;
  int speed = 100;
  // printf("hmmmmmm DR1 = %4d   DL1 = %4d  \n", DR1, DL1);
  // c_hole();
  if (DR1 >= 50 && DL1 >= 50) // use &&
  {
    // time = 0;
    //  printf("*********========== this is start of stright        start_dis=%4d             ===========************ \n", start_dis());
    //  printf("MB = %3d      ML=%3d      MF=%3d      MR=%3d  \n", MB, ML, MF, MR);
    //  printf("temp_i=%4d  \n", Temp_i);

    loop
    {
      time_g();
      // printf("DR2 = %3d ------  DR1 = %3d    \n", DR2, DR1);
      if (DL3 < 60) //|| DL4 < 60)
        picture(cameraL);
      if (DR3 < 60) // || DR4 < 60)
        picture(cameraR);

      read_gps();
      // printf(" DL3=%4d  DL2=%4d  DL1=%4d DF=%4d  DR1=%4d   DR2=%4d   DR3=%4d   \n", DL3, DL2, DL1, DF, DR1, DR2, DR3);

      if (abs(gpsx - gpsx0) >= 59 || abs(gpsy - gpsy0) >= 59)
      {
        // printf("str breaked \n");
        go(0, 0);
        break;
      }
      if (DR1 <= 45 || DL1 <= 45 || DF < 45)
      {
        go(0, 0);
        printf("str breaked DR1<34 \n");
        break;
      }

      if (dir == 1) // toward -y
      {
        err = gpsx - gpsx0 + degree;
      }
      else if (dir == 2) // toward +x
      {
        err = gpsy - gpsy0 + degree - 90;
      }
      else if (dir == 3) // toward +y
      {
        err = gpsx0 - gpsx;
      }
      else if (dir == 4) // toward -x
      {
        err = gpsy0 - gpsy + degree + 90;
      }

      // err = err * 0.9;

      if (err >= 30)
      {
        err = 30;
        speed = 80;
      }
      else if (err <= -30)
      {
        err = -30;
        speed = 80;
      }
      else
        speed = 95;

      if (err < 1 && err > -1)
      {
        go(100, 100);
      }
      else
      {
        go(speed - err, speed + err);
      }
      // printf("speed=%d  err=%d  dir=%d  go(%d,%d)  gps(%4d,%4d) gps0(%4d,%4d) abs(gpsx - gpsx0)=%4d   abs(gpsy - gpsy0)=%4d    \n",
      //        speed, err, dir, speed - err, speed + err, gpsx, gpsy,  gpsx0, gpsy0, abs(gpsx - gpsx0), abs(gpsy - gpsy0));
    }
    vari_updater();
  }
}
