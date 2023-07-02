void time_g();
int c_hole();
void wall_7();
void color_b_sensor();
int lack_of_progress();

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
  if (speed_right < (-99))
  {
    speed_right = (-99);
  }
  if (speed_left < (-99))
  {
    speed_left = (-99);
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
  turn_deg = direction;
  // printf("void turn started !!! \n");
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
  else if (dir == 5)
  {
    turnto(direction + 45);
  }
  else if (dir == 6)
  {
    turnto(direction + 135);
  }
  else if (dir == 7)
  {
    turnto(direction + 225);
  }
  else if (dir == 8)
  {
    turnto(direction - 45);
  }
  turn_deg = 0;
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

    if (DL4 < 91)
    {
      picture(cameraL);
    }
    if (DR4 < 91)
    {
      picture(cameraR);
    }
    err = degree - destination;
    // printf("DR4=%d   DL4=%d   DR3=%d   DL3=%d\n", DR4, DL4, DR3, DL3);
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

void stright()
{
  int err = 0;
  int gpsx_next = 0, gpsy_next = 0;
  if (dir == 1)
  {
    gpsx_next = gps_x_start + (x - xs) * 30;
    gpsy_next = gps_y_start + (y - 2 - ys) * 30;
  }
  else if (dir == 2)
  {
    gpsx_next = gps_x_start + (x + 2 - xs) * 30;
    gpsy_next = gps_y_start + (y - ys) * 30;
  }
  else if (dir == 3)
  {
    gpsx_next = gps_x_start + (x - xs) * 30;
    gpsy_next = gps_y_start + (y + 2 - ys) * 30;
  }
  else if (dir == 4)
  {
    gpsx_next = gps_x_start + (x - 2 - xs) * 30;
    gpsy_next = gps_y_start + (y - ys) * 30;
  }
  else if (dir == 5) // up right
  {
    gpsx_next = gps_x_start + (x + 2 - xs) * 30;
    gpsy_next = gps_y_start + (y - 2 - ys) * 30;
  }
  else if (dir == 6) // down right
  {
    gpsx_next = gps_x_start + (x + 2 - xs) * 30;
    gpsy_next = gps_y_start + (y + 2 - ys) * 30;
  }
  else if (dir == 7) // down left
  {
    gpsx_next = gps_x_start + (x - 2 - xs) * 30;
    gpsy_next = gps_y_start + (y + 2 - ys) * 30;
  }
  else if (dir == 8) // up left
  {
    gpsx_next = gps_x_start + (x - 2 - xs) * 30;
    gpsy_next = gps_y_start + (y - 2 - ys) * 30;
  }
  // int gpsx_t1 = 0;
  // int gpsy_t1 = 0;
  // int time = 0;
  int speed = 100;
  // printf("going forward: DR1 = %4d   DL1 = %4d  dir=%d \n", DR1, DL1, dir);

  if (DR1 >= 50 && DL1 >= 50 && c_hole(1) == 0) // use &&
  {
    loop
    {
      // read_gps();
      // int gpsx_middle = gpsx;
      // int gpsy_middle = gpsy;
      get_degree();
      // if (magh_x != 100 && magh_y != 100)
      time_g();

      if ((x == xs && y == ys && magh_x == xs && magh_y == ys) || lack_counter == 4 || timeh <= 2)
      {
        go(0, 0);
        // printf("finished \n");
        finish_interface = 1;
        break;
      }
      if (lack_of_progress() == 1)
      {
        break;
      }
      // printf("============DR001 = %3d=============== \n", DR001);
      // printf("============DL102 = %3d=============== \n", DL102);
      // printf("============DL203 = %3d=============== \n", DL203);
      if (c_hole(2) == 2)
      {
        break;
      }
      if (DL4 < 91)
      {
        picture(cameraL);
      }
      if (DR4 < 91)
      {
        picture(cameraR);
      }
      get_degree();
      // printf(" DL2=%3d    DL1=%3d   DL0 = %3d  DF=%3d   DR0 =%3d   DR1=%3d    DR2=%3d \n", DL2, DL1, DL0, DF, DR0, DR1, DR2);
      // printf("DR4=%d   DL4=%d   DR3=%d   DL3=%d\n", DR4, DL4, DR3, DL3);
      read_gps();

      // if (abs(gpsx - gpsx0) >= 59 || abs(gpsy - gpsy0) >= 59)
      if ((dir == 2 && (gpsx_next - gpsx) < 2) || (dir == 4 && (gpsx - gpsx_next) < 2) || (dir == 1 && (gpsy - gpsy_next) < 2) || (dir == 3 && (gpsy_next - gpsy) < 2))
      {
        // printf("str breaked gps \n");
        go(0, 0);
        break;
      }
      else if (dir > 4 && (abs(gpsx - gpsx_next) < 2 || abs(gpsy - gpsy_next) < 2))
      {
        // printf("str breaked gps \n");
        go(0, 0);
        break;
      }

      if (DR1 <= 45 || DL1 <= 45 || DF < 45)
      {
        go(0, 0);
        // printf("str breaked DR1<34 \n");
        break;
      }

      if (dir == 1) // toward -y
      {
        err = gpsx - gpsx_next;
        if (err == 0 && degree != 0)
          turnto(0);
        err += degree;
      }
      else if (dir == 2) // toward +x
      {
        err = gpsy - gpsy_next;
        if (err == 0 && degree != 90)
          turnto(90);
        err += degree - 90;
      }
      else if (dir == 3) // toward +y
      {
        err = gpsx_next - gpsx;
        if (err == 0 && abs(degree) <= 178)
          turnto(180);
      }
      else if (dir == 4) // toward -x
      {
        err = gpsy_next - gpsy;
        if (err == 0 && degree != -90)
          turnto(-90);
        err += degree + 90;
      }
      else if (dir == 5) // toward +45
      {
        err = degree - 45;
      }
      else if (dir == 6) // toward +135
      {
        err = degree - 135;
      }
      else if (dir == 7) // toward -135
      {
        err = degree + 135;
      }
      else if (dir == 8) // toward -45
      {
        err = degree + 45;
      }

      // err = err * 0.9;

      if (err >= 30)
      {
        err = 30;
        speed = 70;
      }
      else if (err <= -30)
      {
        err = -30;
        speed = 70;
      }
      else
        speed = 95;

      if (err == 0)
      {
        go(100, 100);
      }
      else if (abs(err) < 10)
      {
        go(speed - err / 2, speed + err / 2);
      }
      else
      {
        go(speed - err, speed + err);
      }
    }
    read_gps();
    x = ((gpsx - gps_x_start + 15) / 30.001) + xs;
    y = ((gpsy - gps_y_start + 15) / 30.001) + ys;
    read_gps();

    // if ((gpsx_middle == gpsx && (dir == 2 || dir == 4)) || (gpsy_middle == gpsy && (dir == 1 || dir == 3)))
    // {
    //   printf(" CALLED AN EMERGENCY EXIT FROM STRAIGHT FOR: 'Being stuck in the wall most likely' || Reason: dir is 2-4 or 1-3 and gps in these respective conditions is not changing\n");
    //   roll_back();
    //   break;
    // }
    // else if (dir > 4 && (gpsx_middle == gpsx || gpsy_middle == gpsy))
    // {
    //   printf(" CALLED AN EMERGENCY EXIT FROM STRAIGHT FOR: 'Being stuck in the wall most likely' || Reason: dir is more than 4 and any of the gpses aren't changing\n");
    //   roll_back();
    //   break;
    // }
  }
}

void roll_str(int z)
{
  // printf(" STRAIGHT CALLDE WITH MODE 2 (BACKWARDS) \n");
  int sp_left = z * 50;
  int sp_right = z * 50;

  loop
  {
    // printf("IN THE ROLL STR     lack of progress = %3d   \n",lack_of_progress());
    // if (lack_of_progress() == 1)
    // {
    //   printf("I GOT A LACK OF PROGRESS   \n");
    //   break;
    // }
    if (((dir == 2 || dir == 4) && abs(gpsx - gpsx_roll) < 2) || ((dir == 1 || dir == 3) && abs(gpsy - gpsy_roll) < 2))
    {
      // printf("str breaked gps (backward straight)\n");
      go(0, 0);
      break;
    }
    else if (dir > 4 && (abs(gpsx - gpsx_roll) < 2 || abs(gpsy - gpsy_roll) < 2))
    {
      // printf("str breaked gps \n");
      go(0, 0);
      break;
    }
    else
    {

      go(sp_left, sp_right);
      read_gps();
      // printf(" gpsx = %3d   gpsy = %3d     gpsx_roll = %3d    gpsy_roll = %3d    \n", gpsx, gpsy, gpsx_roll, gpsy_roll);
    }
  }

  read_gps();
  x = ((gpsx - gps_x_start + 15) / 30.001) + xs;
  y = ((gpsy - gps_y_start + 15) / 30.001) + ys;
  read_gps();
}