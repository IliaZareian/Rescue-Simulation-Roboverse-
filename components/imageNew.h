WbDeviceTag cameraL, cameraR, cameraF;

#define white (red == 0xCF && green == 0xCF && blue == 0xCF)
#define black (red == 0 && green == 0 && blue == 0)
#define darkblue (red == 0x12 && green == 0x1E && blue == 0x20)
#define dark_f !(red == 0x12 && green == 0x1E && blue == 0x20)
#define wall_f !(red == 0x3D && green == 0x7F && blue == 0x8B)
#define lightblue (red > 51 && red < 71 && green > 113 && green < 133 && blue > 124 && blue < 144)
#define gray (red == green && red == blue && red > 0x64)

#define yellow (red == 0xCF && green == 0xC1 && blue == 0x00)
#define redc (red == 0xC5 && green == 0 && blue == 0x4f)
#define khukastary (red == 0xA8 && green == 0xA8 && blue == 0xA8)
#define whitenew (red == green && red == blue && red > 130)
#define blacknew (red == green && red == blue && red < 90)
#define b_hole_shadow (red == 0x0A && green == 0x0A && blue == 0x0A)
#define b_hole_org (red == 0x18 && green == 0x18 && blue == 0x18)
#define b_hole_new (red == green && blue == red && red == 0x1E)

int red, green, blue;
char char_hsu = 0;
char break_loop = 0;
int b_recL = 0, b_recR = 0, b_recM = 0;
int output = 0;
int vr_black_blocks = 0, black_pixel = 0, vr_white_blocks = 0, vr_black_blockskh = 0, vr_white_blockskh = 0;
int hor_black_blocks = 0, white_pixel = 0, hor_white_blocks = 0;
int p_center_x = 0;
int p_center_y = 0;
int pixelx = 0;
int pixely = 0;
int minx_b = 200;
int maxx_b = 0;
int miny_b = 200;
int maxy_b = 0;
int center_x_b = 0;
int center_y_b = 0;
int xh, yh;
int xh2, yh2;
char searching_for_victim;
char founded = 0;
int break_45;
char cameraA;

void turn(int direction);
void turn45();
// void checking_for_victim(int camera)
// {
//   const unsigned char *image = wb_camera_get_image(camera);
//   int width = wb_camera_get_width(camera);
//   for (pixelx = 20; pixelx < 64; pixelx++)
//   {
//     for (pixely = 0; pixely < 40; pixely++)
//     {
//       red = wb_camera_image_get_red(image, width, pixelx, pixely);
//       green = wb_camera_image_get_green(image, width, pixelx, pixely);
//       blue = wb_camera_image_get_blue(image, width, pixelx, pixely);
//       if (yellow || redc || blacknew)
//       {
//         searching_for_victim = 1;
//         break;
//       }
//     }
//   }
// }

void send_supervisor(char type_of_victim)
{

  read_gps();

  WbDeviceTag data_emitter;
  data_emitter = wb_robot_get_device("emitter");
  char message[10];
  int gx = gpsx / 10;
  int gy = gpsy / 10;
  memcpy(&message[0], &gx, 4);
  memcpy(&message[4], &gy, 4);
  message[8] = type_of_victim;
  // info: 11 = right | 14 = left

  read_gps();
  x = ((gpsx - gps_x_start + 15) / 30.001) + xs;
  y = ((gpsy - gps_y_start + 15) / 30.001) + ys;
  read_gps();
  // printf("==========dir == %3d ==========    \n", dir);
  // printf("==========degree == %3d ==========    \n", degree);
  // printf("==========x == %3d      y = %3d  ==========    \n", x, y);
  if (turn_deg == 0)
  {
    if (dir == 1)
    {
      if (cameraA == 'R')
      {
        fm[x + 2][y] = type_of_victim;
      }
      if (cameraA == 'L')
      {
        fm[x - 2][y] = type_of_victim;
      }
    }
    else if (dir == 2)
    {
      if (cameraA == 'R')
      {
        fm[x][y + 2] = type_of_victim;
      }
      if (cameraA == 'L')
      {
        fm[x][y - 2] = type_of_victim;
      }
    }
    else if (dir == 3)
    {
      if (cameraA == 'R')
      {
        fm[x - 2][y] = type_of_victim;
      }
      if (cameraA == 'L')
      {
        fm[x + 2][y] = type_of_victim;
      }
    }
    else if (dir == 4)
    {
      if (cameraA == 'R')
      {
        fm[x][y - 2] = type_of_victim;
      }
      if (cameraA == 'L')
      {
        fm[x][y + 2] = type_of_victim;
      }
    }
    //   else if (dir == 5)
    //   {
    //     if (cameraA == 'R')
    //     {
    //       fm[x + 2][y + 1] = type_of_victim;
    //     }
    //     if (cameraA == 'L')
    //     {
    //       fm[x - 1][y - 2] = type_of_victim;
    //     }
    //   }
    //   else if (dir == 6)
    //   {
    //     if (cameraA == 'R')
    //     {
    //       fm[x - 1][y + 2] = type_of_victim;
    //     }
    //     if (cameraA == 'L')
    //     {
    //       fm[x + 2][y - 1] = type_of_victim;
    //     }
    //   }
    //   else if (dir == 7)
    //   {
    //     if (cameraA == 'R')
    //     {
    //       fm[x - 2][y + 1] = type_of_victim;
    //     }
    //     if (cameraA == 'L')
    //     {
    //       fm[x - 1][y + 2] = type_of_victim;
    //     }
    //   }
    //   else if (dir == 8)
    //   {
    //     if (cameraA == 'R')
    //     {
    //       fm[x + 1][y - 2] = type_of_victim;
    //     }
    //     if (cameraA == 'L')
    //     {
    //       fm[x - 2][y + 1] = type_of_victim;
    //     }
    //   }
  }

  else if (turn_deg == 90)
  {
    if ((dir == 1 || dir == 5) && degree <= 30)
    {
      fm[x - 2][y - 1] = type_of_victim;
    }
    else if ((dir == 2 || dir == 6) && degree <= 120)
    {
      fm[x + 1][y - 2] = type_of_victim;
    }
    else if ((dir == 3 || dir == 7) && degree <= -150)
    {
      fm[x + 2][y + 1] = type_of_victim;
    }
    else if ((dir == 4 || dir == 8) && degree <= -60)
    {
      fm[x - 1][y + 2] = type_of_victim;
    }

    else if ((dir == 1 || dir == 5) && degree > 30)
    {
      fm[x - 1][y - 2] = type_of_victim;
    }
    else if ((dir == 2 || dir == 6) && degree > 120)
    {
      fm[x + 2][y - 1] = type_of_victim;
    }
    else if ((dir == 3 || dir == 7) && degree > -150)
    {
      fm[x + 1][y + 2] = type_of_victim;
    }
    else if ((dir == 4 || dir == 8) && degree > -60)
    {
      fm[x - 2][y + 1] = type_of_victim;
    }
  }

  else if (turn_deg == -90)
  {
    if ((dir == 1 || dir == 8) && degree >= -30)
    {
      fm[x + 2][y - 1] = type_of_victim;
    }
    else if ((dir == 2 || dir == 5) && degree >= 60)
    {
      fm[x + 1][y + 2] = type_of_victim;
    }
    else if ((dir == 3 || dir == 6) && degree >= 150)
    {
      fm[x - 2][y + 1] = type_of_victim;
    }
    else if ((dir == 4 || dir == 7) && degree <= -120)
    {
      fm[x - 1][y - 2] = type_of_victim;
    }

    else if ((dir == 1 || dir == 8) && degree < -30)
    {
      fm[x + 1][y - 2] = type_of_victim;
    }
    else if ((dir == 2 || dir == 5) && degree > 60)
    {
      fm[x + 2][y + 1] = type_of_victim;
    }
    else if ((dir == 3 || dir == 6) && degree < -150)
    {
      fm[x - 1][y + 2] = type_of_victim;
    }
    else if ((dir == 4 || dir == 7) && degree > -120)
    {
      fm[x - 2][y - 1] = type_of_victim;
    }
  }

  // printf("%s\n", message);
  go(0, 0);
  delay(2000);
  wb_emitter_send(data_emitter, message, 9);
  delay(1000);
  // delay(2000);
}

void min_max_xy(int camera)
{
  const unsigned char *image = wb_camera_get_image(camera);
  int width = wb_camera_get_width(camera);
  founded = 0;
  break_loop = 0;
  minx_b = 200;
  maxx_b = 0;
  miny_b = 200;
  maxy_b = 0;
  for (xh = 0; xh < 64; xh++) // this for, only finds min & max of HSU
  {
    for (yh = 0; yh < 40; yh++)
    {
      red = wb_camera_image_get_red(image, width, xh, yh);
      green = wb_camera_image_get_green(image, width, xh, yh);
      blue = wb_camera_image_get_blue(image, width, xh, yh);
      if (whitenew && red != 137 && red != 192 && red != 207)
      {
        if (xh < minx_b)
        {
          minx_b = xh;
        }

        if (xh > maxx_b)
        {
          maxx_b = xh;
        }
        if (yh < miny_b)
        {
          miny_b = yh;
        }
        if (yh > maxy_b)
        {
          maxy_b = yh;
        }
      }
      // if (miny > 60 && minx > 70)
      // break;
    }
  }
  // printf("maxy_b=%3d  miny_b=%3d  maxx_b=%3d  minx_b=%3d \n", maxy_b, miny_b, maxx_b, minx_b);
  center_x_b = (minx_b + maxx_b) / 2;
  center_y_b = (miny_b + maxy_b) / 2;
}

char fopc_type(int camera)
{
  // if (camera == 11)
  // {

  //   printf("***   fops detected  on Right camera *** \n");
  // }
  // else if (camera == 14)
  // {
  //   printf("***   fops detected  on Left camera ***** \n");
  // }

  const unsigned char *image = wb_camera_get_image(camera);
  int width = wb_camera_get_width(camera);
  int pixely = 0;
  white_pixel = 0;
  black_pixel = 0;
  // int red_p = 0;
  // int yellow_p = 0;
  // printf("fopc detected \n");
  founded = 0;

  break_loop = 0;

  int reddss = 0;
  int yellowss = 0;

  break_loop = 0;

  for (int pixelx = 20; pixelx < 63; pixelx++) // finding red and yellow
  {
    for (pixely = 20; pixely < 39; pixely++)
    {
      red = wb_camera_image_get_red(image, width, pixelx, pixely);
      green = wb_camera_image_get_green(image, width, pixelx, pixely);
      blue = wb_camera_image_get_blue(image, width, pixelx, pixely);
      if (founded == 1)
      {
        break;
      }
      if (red == 0xCF && green == 0xC1 && blue == 0x00)
      {
        reddss++;
        printf("red=%d \n", reddss);
      }
      if (red == 0xC5 && green == 0 && blue == 0x4f)
      {
        yellowss++;
        printf("yellow=%d \n", yellowss);
      }
      if (reddss >= 15 && vicData[x][y] == 0)
      {
        // output = YELLOW;
        founded = 1;
        if (break_loop == 1)
          break;
        printf("injured by ORGANIC PEROXIDE  \n");
        send_supervisor('O');

        vicData[x][y] = 1;

        // set_vic_to_map(camera, 'O');
        break_45 = 1;
        break;
      }
      else if (yellowss >= 15 && vicData[x][y] == 0)
      {
        founded = 1;
        // output = RED;
        if (break_loop == 1)
          break;
        printf("injured by flammable gas   \n");

        send_supervisor('F');

        vicData[x][y] = 1;

        // set_vic_to_map(camera, 'F');
        break_45 = 1;
        break;
      }
    }
  }

  // printf("fopc is complete \n");
  min_max_xy(camera);
  // printf("blacknew=%3d   white=%3d \n", black_pixel, white_pixel);
  // printf("xh=%d  yh=%d  centerx=%3d center_y=%3d  min_of_y=%3d max_of_y=%3d _min_of_x=%3d max_of_x=%3d whites=%3d blacks=%3d \n", xh, yh, center_x_b, center_y_b, min_of_y_b, max_of_y_b, min_of_x_b, max_of_x_b, white_pixel, black_pixel);

  for (yh = center_y_b + 4; yh < maxy_b; yh++)
  {
    red = wb_camera_image_get_red(image, width, center_x_b, yh);
    green = wb_camera_image_get_green(image, width, center_x_b, yh);
    blue = wb_camera_image_get_blue(image, width, center_x_b, yh);
    if (blacknew)
    {
      black_pixel++;
    }
    if (white)
    {
      white_pixel++;
    }
    // printf("blacknew=%3d   white=%3d \n", black_pixel, white_pixel);
  }

  if (minx_b != 0 && minx_b != 63 && maxx_b != 0 && maxx_b != 63)
  {
    if (black_pixel > white_pixel && vicData[x][y] == 0 && black_pixel > 3)
    {
      go(0, 0);
      // printf("injured by COROISIVE  \n");
      send_supervisor('C');

      vicData[x][y] = 1;

      // set_vic_to_map(camera, 'C');
      break_45 = 1;

      // break;
    }
    else if (black_pixel < white_pixel && white_pixel > 3)
    {
      if (vicData[x][y] == 0)
      {
        // printf("injured by poison \n");
        send_supervisor('P');

        vicData[x][y] = 1;

        // set_vic_to_map(camera, 'P');
        break_45 = 1;
        founded = 1;
      }
    }
    else
    {
      // printf("nothing \n");
    }
  }
  else
  {
    // printf("not complete\n");
    break_loop = 1;
  }
  return output;
}

char word_victim(int camera)
{
  int p_minx = 200;
  int p_maxx = 0;
  int p_miny = 200;
  int p_maxy = 0;
  int p_center_x = 0;
  int p_center_y = 0;
  int vr_black_blocks = 0, vr_white_blocks = 0;
  black_pixel = 0;
  white_pixel = 0;
  hor_white_blocks = 0;
  hor_black_blocks = 0;
  p_minx = 200;
  p_maxx = 0;
  p_miny = 200;
  p_maxy = 0;
  p_center_x = 0;
  p_center_y = 0;
  break_loop = 0;
  // if (camera == 11)
  //   printf(">>>>>>>>>>>>>   HSU detected  on Right camera  *****\n");
  // else // if (camera == 20)
  //   printf(">>>>>>>>>>>>>    HSU detected  on Left camera  \n****");

  int output = 0;
  const unsigned char *image = wb_camera_get_image(camera);
  int width = wb_camera_get_width(camera);

  for (xh = 0; xh < 64; xh++) // this for, only finds min & max of HSU
  {
    for (yh = 0; yh < 40; yh++)
    {
      red = wb_camera_image_get_red(image, width, xh, yh);
      green = wb_camera_image_get_green(image, width, xh, yh);
      blue = wb_camera_image_get_blue(image, width, xh, yh);
      if (blacknew)
      {
        if (xh < p_minx)
        {
          // printf("camera=%d first pix x=%d , %d   color=%d  %d  %d  \n", camera, xh, yh, red, green, blue);
          p_minx = xh;
        }
        if (xh > p_maxx)
        {
          p_maxx = xh;
        }
        if (yh < p_miny)
        {
          p_miny = yh;
        }
        if (yh > p_maxy)
        {
          p_maxy = yh;
        }
        if (red == 41 && green == 41 && red == 41)
        {
          // printf("got it\n");
        }
      }
    }
  }
  p_center_x = (p_minx + p_maxx) / 2;
  p_center_y = (p_miny + p_maxy) / 2;

  for (yh = p_miny; yh <= p_maxy; yh++) // counting white blocks & black blocks
  {
    red = wb_camera_image_get_red(image, width, p_center_x, yh);
    green = wb_camera_image_get_green(image, width, p_center_x, yh);
    blue = wb_camera_image_get_blue(image, width, p_center_x, yh);
    /// vertical blocks calculation///
    if (white)
    {
      black_pixel = 0;
      white_pixel++;
      if (white_pixel == 1)
      {
        vr_white_blocks++;
      }
    }
    else if (blacknew)
    {
      white_pixel = 0;
      black_pixel++;
      if (black_pixel == 1)
      {
        vr_black_blocks++;
      }
    }

    else
    {
      white_pixel = 0;
      black_pixel = 0;
    }
    if (break_loop == 1)
    {
      break;
    }
  }
  /// horizontal blocks calculation///
  black_pixel = 0;
  white_pixel = 0;

  for (xh = p_minx; xh <= p_maxx; xh++)
  {
    red = wb_camera_image_get_red(image, width, xh, p_center_y);
    green = wb_camera_image_get_green(image, width, xh, p_center_y);
    blue = wb_camera_image_get_blue(image, width, xh, p_center_y);
    if (white)
    {
      black_pixel = 0;
      white_pixel++;
      if (white_pixel == 1)
      {
        hor_white_blocks++;
      }
    }
    else if (blacknew)
    {
      white_pixel = 0;
      black_pixel++;
      if (black_pixel == 1)
      {
        hor_black_blocks++;
      }
    }
    else
    {
      white_pixel = 0;
      black_pixel = 0;
    }
    if (break_loop == 1)
      break;
  }

  //
  //
  // printf("camera=%d  \n", camera);
  // printf("p_center_x=%3d  p_center_y=%3d \n", p_center_x, p_center_y);
  // printf("p_min_of_x=%3d  p_max_of_x=%3d  p_min_of_y=%3d  p_max_of_y=%3d   \n", p_min_of_x, p_max_of_x, p_min_of_y, p_max_of_y);
  // printf("hor_black_blocks=%3d  hor_white_blocks=%3d  vr_white=%3d  vr_black=%3d  whitepixels=%d  black pixels=%d  \n", hor_black_blocks, hor_white_blocks, vr_white_blocks, vr_black_blocks, white_pixel, black_pixel);
  if (p_minx != 0 && p_minx != 63 && p_maxx != 0 && p_maxx != 63) // picture is complete
  {
    // printf("picture is complete\n");

    //
    //
    //

    //* s detection ////
    if (vr_black_blocks == 3 && vr_white_blocks == 2 && hor_black_blocks == 1 && vicData[x][y] == 0 && blue != 0x99)
    {
      // printf("S is victim \n");
      send_supervisor('S');

      vicData[x][y] = 1;

      // set_vic_to_map(camera, 'S');
      break_45 = 1;
    }
    //* end of S detection ////
    //
    //
    //
    //
    //
    //* u detection ////
    else if (hor_white_blocks == 1 && hor_black_blocks == 2 && vr_black_blocks == 1 && vr_white_blocks == 1 && vicData[x][y] == 0 && blue != 0x99)
    {
      // go(0, 0);

      // printf("U is victim \n");
      send_supervisor('U');

      vicData[x][y] = 1;

      // set_vic_to_map(camera, 'U');
      break_45 = 1;
    }
    //* end of U detection ////
    //
    //
    //
    //
    //* h detection ////
    else if (vr_black_blocks == 1 && vr_white_blocks == 2 && vicData[x][y] == 0 && blue != 0x99)
    {
      // printf("H is victim \n");
      send_supervisor('H');

      vicData[x][y] = 1;

      //  set_vic_to_map(camera, 'H');
      break_45 = 1;
    }
    //*end of H detection ////
    else
    {
      fopc_type(camera);
    }
  }
  else
  {
    // printf("half of picture \n");
    break_loop = 1;
  }
  // printf("break_loop=%3d \n", break_loop);
  return output;
}

void picture(int camera)
{ //  in this void we specified which kind of victim we have
  const unsigned char *image = wb_camera_get_image(camera);
  int width = wb_camera_get_width(camera);
  int red, green, blue;
  int pixelx, pixely;
  int whited = 0, int_blue = 0, other_color = 0, maximum_bw = 0;
  int int_yellow = 0;
  char_hsu = false;
  if (camera == 11)
    cameraA = 'R';
  else if (camera == 14)
    cameraA = 'L';

  for (pixely = 0; pixely <= 26; pixely += 2) // if robot speed become low we can increase 3
  {
    whited = 0;
    black_pixel = 0;
    int_blue = 0;
    other_color = 0;
    for (pixelx = 0; pixelx < 64; pixelx++)
    {
      red = wb_camera_image_get_red(image, width, pixelx, pixely);
      green = wb_camera_image_get_green(image, width, pixelx, pixely);
      blue = wb_camera_image_get_blue(image, width, pixelx, pixely);
      if (darkblue || lightblue)
      {
        int_blue++;
      }
      else if (whitenew)
      {
        whited++;
      }
      else if (blacknew || gray)
      {
        black_pixel++;
      }
      else if (yellow || redc)
      {
        int_yellow++;
      }
      else
      {
        other_color++;
      }
      maximum_bw = black_pixel + whited;
    }
    // printf("other_color_pic=%d   whited_pic=%d    int_blue_pic=%d      int_yellow_pic=%d  black_pixel_pic=%d  \n", other_color, whited, int_blue, int_yellow, black_pixel);
    if (red == green && red == blue && red == 0x99) // gray
    {
      // printf("this is a saved victim \n");
      break;
    }
    if (whited >= 2 && int_blue >= 2 && int_blue <= 50 && int_blue >= 15 && other_color == 0 && maximum_bw >= 6) //&& black_pixel > 0)
    {
      char_hsu = true;
      // printf("victim detected");
      break;
    }
  }
  if (char_hsu == true)
  {
    word_victim(camera);
  }
  else if (((other_color >= 0 && int_blue <= 50 && int_blue >= 15)) || (int_yellow > 0 && int_blue <= 50))
  {
    fopc_type(camera);
  }
}

int c_hole(int mode)
{
  int answer = 0;
  const unsigned char *image = wb_camera_get_image(cameraF);
  int width = wb_camera_get_width(cameraF);

  // printf("==========im entering c_hole==========   \n");
  b_recL = 0;
  b_recR = 0;
  b_recM = 0;

  for (xh = 0; xh < 64; xh++)
  {
    red = wb_camera_image_get_red(image, width, xh, 0);
    green = wb_camera_image_get_green(image, width, xh, 0);
    blue = wb_camera_image_get_blue(image, width, xh, 0);
    if (b_hole_shadow || b_hole_org || b_hole_new)
    {
      if (xh < 10)
        b_recL++;
      else if (xh > 25 && xh < 35)
        b_recM++;
      else if (xh > 50)
        b_recR++;
      // printf("b_recL = %3d     b_recR = %3d   b_recM =%3d   \n", b_recL, b_recR, b_recM);
    }
  }
  // printf("DR1=%3d DL1=%3d \n", DR1, DL1);

  if (mode == 1 && x % 2 == 0 && y % 2 == 0 && dir <= 4)
  {
    if (b_recL > 0 && b_recM > 0 && b_recR > 0) // check
    {
      // printf("there is a black hole in front\n");
      if (dir == 1)
      {
        for (int iy = y - 6; iy <= y - 2; iy++)
        {
          for (int ix = x - 2; ix <= x + 2; ix++)
          {
            if (fm[ix][iy] == 2 || fm[ix][iy] == 11)
              return 1;
          }
        }

        for (int iy = y - 6; iy <= y - 2; iy++)
        {
          for (int ix = x - 2; ix <= x + 2; ix++)
          {
            if ((ix == x - 1 || ix == x + 1) && (iy == y - 3 || iy == y - 5))
            {
              fm[ix][iy] = 2;
            }
            else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
              fm[ix][iy] = 11;
          }
        }

        if (DF < 182 && DL0 < 182 && DR0 < 182)
        {
          fm[x][y - 6] = 1;
          fm[x - 1][y - 6] = 1;
          fm[x - 2][y - 6] = 1;
          fm[x + 1][y - 6] = 1;
          fm[x + 2][y - 6] = 1;
        }
        if (DL0 < 182 && DR0 > 182)
        {
          fm[x][y - 6] = 1;
          fm[x - 1][y - 6] = 1;
          fm[x - 2][y - 6] = 1;
        }
        if (DR0 < 182 && DL0 > 182)
        {
          fm[x][y - 6] = 1;
          fm[x + 1][y - 6] = 1;
          fm[x + 2][y - 6] = 1;
        }

        if (DR001 < 160 && DR102 < 160)
        {
          fm[x + 2][y - 2] = 1;
          fm[x + 2][y - 3] = 1;
          fm[x + 2][y - 4] = 1;
          fm[x + 2][y - 5] = 1;
          fm[x + 2][y - 6] = 1;
        }
        if (DR001 < 160 && DR102 > 160)
        {
          fm[x + 2][y - 4] = 1;
          fm[x + 2][y - 5] = 1;
          fm[x + 2][y - 6] = 1;
        }
        if (DR001 > 160 && DR102 < 160)
        {
          fm[x + 2][y - 2] = 1;
          fm[x + 2][y - 3] = 1;
          fm[x + 2][y - 4] = 1;
        }

        if (DL001 < 160 && DL102 < 160)
        {
          fm[x - 2][y - 2] = 1;
          fm[x - 2][y - 3] = 1;
          fm[x - 2][y - 4] = 1;
          fm[x - 2][y - 5] = 1;
          fm[x - 2][y - 6] = 1;
        }
        if (DL001 < 160 && DL102 > 160)
        {
          fm[x - 2][y - 4] = 1;
          fm[x - 2][y - 5] = 1;
          fm[x - 2][y - 6] = 1;
        }
        if (DL001 > 160 && DL102 < 160)
        {
          fm[x - 2][y - 2] = 1;
          fm[x - 2][y - 3] = 1;
          fm[x - 2][y - 4] = 1;
        }
      }
      else if (dir == 2)
      {
        for (int iy = y - 2; iy <= y + 2; iy++)
        {
          for (int ix = x + 2; ix <= x + 6; ix++)
          {
            if (fm[ix][iy] == 2 || fm[ix][iy] == 11)
              return 1;
          }
        }
        for (int iy = y - 2; iy <= y + 2; iy++)
        {
          for (int ix = x + 2; ix <= x + 6; ix++)
          {
            if ((ix == x + 3 || ix == x + 5) && (iy == y - 1 || iy == y + 1))
            {
              fm[ix][iy] = 2;
            }
            else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
              fm[ix][iy] = 11;
          }
        }

        if (DF < 182 && DL0 < 182 && DR0 < 182)
        {
          fm[x + 6][y] = 1;
          fm[x + 6][y - 1] = 1;
          fm[x + 6][y - 2] = 1;
          fm[x + 6][y + 1] = 1;
          fm[x + 6][y + 2] = 1;
        }
        if (DL0 < 182 && DR0 > 182)
        {
          fm[x + 6][y] = 1;
          fm[x + 6][y - 1] = 1;
          fm[x + 6][y - 2] = 1;
        }
        if (DR0 < 182 && DL0 > 182)
        {
          fm[x + 6][y] = 1;
          fm[x + 6][y + 1] = 1;
          fm[x + 6][y + 2] = 1;
        }

        if (DR001 < 160 && DR102 < 160)
        {
          fm[x + 2][y + 2] = 1;
          fm[x + 3][y + 2] = 1;
          fm[x + 4][y + 2] = 1;
          fm[x + 5][y + 2] = 1;
          fm[x + 6][y + 2] = 1;
        }
        if (DR001 < 160 && DR102 > 160)
        {
          fm[x + 4][y + 2] = 1;
          fm[x + 5][y + 2] = 1;
          fm[x + 6][y + 2] = 1;
        }
        if (DR001 > 160 && DR102 < 160)
        {
          fm[x + 2][y + 2] = 1;
          fm[x + 3][y + 2] = 1;
          fm[x + 4][y + 2] = 1;
        }

        if (DL001 < 160 && DL102 < 160)
        {
          fm[x + 2][y - 2] = 1;
          fm[x + 3][y - 2] = 1;
          fm[x + 4][y - 2] = 1;
          fm[x + 5][y - 2] = 1;
          fm[x + 6][y - 2] = 1;
        }
        if (DL001 < 160 && DL102 > 160)
        {
          fm[x + 4][y - 2] = 1;
          fm[x + 5][y - 2] = 1;
          fm[x + 6][y - 2] = 1;
        }
        if (DL001 > 160 && DL102 < 160)
        {
          fm[x + 2][y - 2] = 1;
          fm[x + 3][y - 2] = 1;
          fm[x + 4][y - 2] = 1;
        }
      }
      else if (dir == 3)
      {
        for (int iy = y + 2; iy <= y + 6; iy++)
        {
          for (int ix = x - 2; ix <= x + 2; ix++)
          {
            if (fm[ix][iy] == 2 || fm[ix][iy] == 11)
              return 1;
          }
        }
        for (int iy = y + 2; iy <= y + 6; iy++)
        {
          for (int ix = x - 2; ix <= x + 2; ix++)
          {
            if ((ix == x + 1 || ix == x - 1) && (iy == y + 3 || iy == y + 5))
            {
              fm[ix][iy] = 2;
            }
            else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
              fm[ix][iy] = 11;
          }
        }

        if (DF < 182 && DL0 < 182 && DR0 < 182)
        {
          fm[x][y + 6] = 1;
          fm[x - 1][y + 6] = 1;
          fm[x - 2][y + 6] = 1;
          fm[x + 1][y + 6] = 1;
          fm[x + 2][y + 6] = 1;
        }
        if (DL0 < 182 && DR0 > 182)
        {
          fm[x][y + 6] = 1;
          fm[x + 1][y + 6] = 1;
          fm[x + 2][y + 6] = 1;
        }
        if (DR0 < 182 && DL0 > 182)
        {
          fm[x][y + 6] = 1;
          fm[x - 1][y + 6] = 1;
          fm[x - 2][y + 6] = 1;
        }

        if (DR001 < 160 && DR102 < 160)
        {
          fm[x - 2][y + 2] = 1;
          fm[x - 2][y + 3] = 1;
          fm[x - 2][y + 4] = 1;
          fm[x - 2][y + 5] = 1;
          fm[x - 2][y + 6] = 1;
        }
        if (DR001 < 160 && DR102 > 160)
        {
          fm[x - 2][y + 4] = 1;
          fm[x - 2][y + 5] = 1;
          fm[x - 2][y + 6] = 1;
        }
        if (DR001 > 160 && DR102 < 160)
        {
          fm[x - 2][y + 2] = 1;
          fm[x - 2][y + 3] = 1;
          fm[x - 2][y + 4] = 1;
        }

        if (DL001 < 160 && DL102 < 160)
        {
          fm[x + 2][y + 2] = 1;
          fm[x + 2][y + 3] = 1;
          fm[x + 2][y + 4] = 1;
          fm[x + 2][y + 5] = 1;
          fm[x + 2][y + 6] = 1;
        }
        if (DL001 < 160 && DL102 > 160)
        {
          fm[x + 2][y + 4] = 1;
          fm[x + 2][y + 5] = 1;
          fm[x + 2][y + 6] = 1;
        }
        if (DL001 > 160 && DL102 < 160)
        {
          fm[x + 2][y + 2] = 1;
          fm[x + 2][y + 3] = 1;
          fm[x + 2][y + 4] = 1;
        }
      }
      else if (dir == 4)
      {
        for (int iy = y - 2; iy <= y + 2; iy++)
        {
          for (int ix = x - 6; ix <= x - 2; ix++)
          {
            if (fm[ix][iy] == 2 || fm[ix][iy] == 11)
              return 1;
          }
        }

        for (int iy = y - 2; iy <= y + 2; iy++)
        {
          for (int ix = x - 6; ix <= x - 2; ix++)
          {
            if ((ix == x - 3 || ix == x - 5) && (iy == y - 1 || iy == y + 1))
            {
              fm[ix][iy] = 2;
            }
            else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
              fm[ix][iy] = 11;
          }
        }

        if (DF < 182 && DL0 < 182 && DR0 < 182)
        {
          fm[x - 6][y] = 1;
          fm[x - 6][y - 1] = 1;
          fm[x - 6][y - 2] = 1;
          fm[x - 6][y + 1] = 1;
          fm[x - 6][y + 2] = 1;
        }
        if (DL0 < 182 && DR0 > 182)
        {
          fm[x - 6][y] = 1;
          fm[x - 6][y + 1] = 1;
          fm[x - 6][y + 2] = 1;
        }
        if (DR0 < 182 && DL0 > 182)
        {
          fm[x - 6][y] = 1;
          fm[x - 6][y - 1] = 1;
          fm[x - 6][y - 2] = 1;
        }

        if (DR001 < 160 && DR102 < 160)
        {
          fm[x - 2][y - 2] = 1;
          fm[x - 3][y - 2] = 1;
          fm[x - 4][y - 2] = 1;
          fm[x - 5][y - 2] = 1;
          fm[x - 6][y - 2] = 1;
        }
        if (DR001 < 160 && DR102 > 160)
        {
          fm[x - 4][y - 2] = 1;
          fm[x - 5][y - 2] = 1;
          fm[x - 6][y - 2] = 1;
        }
        if (DR001 > 160 && DR102 < 160)
        {
          fm[x - 2][y - 2] = 1;
          fm[x - 3][y - 2] = 1;
          fm[x - 4][y - 2] = 1;
        }

        if (DL001 < 160 && DL102 < 160)
        {
          fm[x - 2][y + 2] = 1;
          fm[x - 3][y + 2] = 1;
          fm[x - 4][y + 2] = 1;
          fm[x - 5][y + 2] = 1;
          fm[x - 6][y + 2] = 1;
        }
        if (DL001 < 160 && DL102 > 160)
        {
          fm[x - 4][y + 2] = 1;
          fm[x - 5][y + 2] = 1;
          fm[x - 6][y + 2] = 1;
        }
        if (DL001 > 160 && DL102 < 160)
        {
          fm[x - 2][y + 2] = 1;
          fm[x - 3][y + 2] = 1;
          fm[x - 4][y + 2] = 1;
        }
      }
      answer = 1;
    }
    else if (b_recL > 0 && b_recM >= 0 && b_recR == 0 && DR0 < 65 && x % 4 == 0 && y % 4 == 0)
    {
      // printf("there is a black hole in front & there is a wall on right\n");
      if (dir == 1)
      {
        for (int iy = y - 6; iy <= y - 2; iy++)
        {
          for (int ix = x - 2; ix <= x + 2; ix++)
          {
            if (fm[ix][iy] == 2 || fm[ix][iy] == 11)
              return 1;
          }
        }

        for (int iy = y - 6; iy <= y - 2; iy++)
        {
          for (int ix = x - 2; ix <= x + 2; ix++)
          {
            if ((ix == x - 1 || ix == x + 1) && (iy == y - 3 || iy == y - 5))
            {
              fm[ix][iy] = 2;
            }
            else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
              fm[ix][iy] = 11;
          }
        }

        if (DF < 182 && DL0 < 182 && DR0 < 182)
        {
          fm[x][y - 6] = 1;
          fm[x - 1][y - 6] = 1;
          fm[x - 2][y - 6] = 1;
          fm[x + 1][y - 6] = 1;
          fm[x + 2][y - 6] = 1;
        }
        if (DL0 < 182 && DR0 > 182)
        {
          fm[x][y - 6] = 1;
          fm[x - 1][y - 6] = 1;
          fm[x - 2][y - 6] = 1;
        }
        if (DR0 < 182 && DL0 > 182)
        {
          fm[x][y - 6] = 1;
          fm[x + 1][y - 6] = 1;
          fm[x + 2][y - 6] = 1;
        }

        if (DR001 < 160 && DR102 < 160)
        {
          fm[x + 2][y - 2] = 1;
          fm[x + 2][y - 3] = 1;
          fm[x + 2][y - 4] = 1;
          fm[x + 2][y - 5] = 1;
          fm[x + 2][y - 6] = 1;
        }
        if (DR001 < 160 && DR102 > 160)
        {
          fm[x + 2][y - 4] = 1;
          fm[x + 2][y - 5] = 1;
          fm[x + 2][y - 6] = 1;
        }
        if (DR001 > 160 && DR102 < 160)
        {
          fm[x + 2][y - 2] = 1;
          fm[x + 2][y - 3] = 1;
          fm[x + 2][y - 4] = 1;
        }

        if (DL001 < 160 && DL102 < 160)
        {
          fm[x - 2][y - 2] = 1;
          fm[x - 2][y - 3] = 1;
          fm[x - 2][y - 4] = 1;
          fm[x - 2][y - 5] = 1;
          fm[x - 2][y - 6] = 1;
        }
        if (DL001 < 160 && DL102 > 160)
        {
          fm[x - 2][y - 4] = 1;
          fm[x - 2][y - 5] = 1;
          fm[x - 2][y - 6] = 1;
        }
        if (DL001 > 160 && DL102 < 160)
        {
          fm[x - 2][y - 2] = 1;
          fm[x - 2][y - 3] = 1;
          fm[x - 2][y - 4] = 1;
        }
      }
      else if (dir == 2)
      {
        for (int iy = y - 2; iy <= y + 2; iy++)
        {
          for (int ix = x + 2; ix <= x + 6; ix++)
          {
            if (fm[ix][iy] == 2 || fm[ix][iy] == 11)
              return 1;
          }
        }
        for (int iy = y - 2; iy <= y + 2; iy++)
        {
          for (int ix = x + 2; ix <= x + 6; ix++)
          {
            if ((ix == x + 3 || ix == x + 5) && (iy == y - 1 || iy == y + 1))
            {
              fm[ix][iy] = 2;
            }
            else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
              fm[ix][iy] = 11;
          }
        }

        if (DF < 182 && DL0 < 182 && DR0 < 182)
        {
          fm[x + 6][y] = 1;
          fm[x + 6][y - 1] = 1;
          fm[x + 6][y - 2] = 1;
          fm[x + 6][y + 1] = 1;
          fm[x + 6][y + 2] = 1;
        }
        if (DL0 < 182 && DR0 > 182)
        {
          fm[x + 6][y] = 1;
          fm[x + 6][y - 1] = 1;
          fm[x + 6][y - 2] = 1;
        }
        if (DR0 < 182 && DL0 > 182)
        {
          fm[x + 6][y] = 1;
          fm[x + 6][y + 1] = 1;
          fm[x + 6][y + 2] = 1;
        }

        if (DR001 < 160 && DR102 < 160)
        {
          fm[x + 2][y + 2] = 1;
          fm[x + 3][y + 2] = 1;
          fm[x + 4][y + 2] = 1;
          fm[x + 5][y + 2] = 1;
          fm[x + 6][y + 2] = 1;
        }
        if (DR001 < 160 && DR102 > 160)
        {
          fm[x + 4][y + 2] = 1;
          fm[x + 5][y + 2] = 1;
          fm[x + 6][y + 2] = 1;
        }
        if (DR001 > 160 && DR102 < 160)
        {
          fm[x + 2][y + 2] = 1;
          fm[x + 3][y + 2] = 1;
          fm[x + 4][y + 2] = 1;
        }

        if (DL001 < 160 && DL102 < 160)
        {
          fm[x + 2][y - 2] = 1;
          fm[x + 3][y - 2] = 1;
          fm[x + 4][y - 2] = 1;
          fm[x + 5][y - 2] = 1;
          fm[x + 6][y - 2] = 1;
        }
        if (DL001 < 160 && DL102 > 160)
        {
          fm[x + 4][y - 2] = 1;
          fm[x + 5][y - 2] = 1;
          fm[x + 6][y - 2] = 1;
        }
        if (DL001 > 160 && DL102 < 160)
        {
          fm[x + 2][y - 2] = 1;
          fm[x + 3][y - 2] = 1;
          fm[x + 4][y - 2] = 1;
        }
      }
      else if (dir == 3)
      {
        for (int iy = y + 2; iy <= y + 6; iy++)
        {
          for (int ix = x - 2; ix <= x + 2; ix++)
          {
            if (fm[ix][iy] == 2 || fm[ix][iy] == 11)
              return 1;
          }
        }
        for (int iy = y + 2; iy <= y + 6; iy++)
        {
          for (int ix = x - 2; ix <= x + 2; ix++)
          {
            if ((ix == x + 1 || ix == x - 1) && (iy == y + 3 || iy == y + 5))
            {
              fm[ix][iy] = 2;
            }
            else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
              fm[ix][iy] = 11;
          }
        }

        if (DF < 182 && DL0 < 182 && DR0 < 182)
        {
          fm[x][y + 6] = 1;
          fm[x - 1][y + 6] = 1;
          fm[x - 2][y + 6] = 1;
          fm[x + 1][y + 6] = 1;
          fm[x + 2][y + 6] = 1;
        }
        if (DL0 < 182 && DR0 > 182)
        {
          fm[x][y + 6] = 1;
          fm[x + 1][y + 6] = 1;
          fm[x + 2][y + 6] = 1;
        }
        if (DR0 < 182 && DL0 > 182)
        {
          fm[x][y + 6] = 1;
          fm[x - 1][y + 6] = 1;
          fm[x - 2][y + 6] = 1;
        }

        if (DR001 < 160 && DR102 < 160)
        {
          fm[x - 2][y + 2] = 1;
          fm[x - 2][y + 3] = 1;
          fm[x - 2][y + 4] = 1;
          fm[x - 2][y + 5] = 1;
          fm[x - 2][y + 6] = 1;
        }
        if (DR001 < 160 && DR102 > 160)
        {
          fm[x - 2][y + 4] = 1;
          fm[x - 2][y + 5] = 1;
          fm[x - 2][y + 6] = 1;
        }
        if (DR001 > 160 && DR102 < 160)
        {
          fm[x - 2][y + 2] = 1;
          fm[x - 2][y + 3] = 1;
          fm[x - 2][y + 4] = 1;
        }

        if (DL001 < 160 && DL102 < 160)
        {
          fm[x + 2][y + 2] = 1;
          fm[x + 2][y + 3] = 1;
          fm[x + 2][y + 4] = 1;
          fm[x + 2][y + 5] = 1;
          fm[x + 2][y + 6] = 1;
        }
        if (DL001 < 160 && DL102 > 160)
        {
          fm[x + 2][y + 4] = 1;
          fm[x + 2][y + 5] = 1;
          fm[x + 2][y + 6] = 1;
        }
        if (DL001 > 160 && DL102 < 160)
        {
          fm[x + 2][y + 2] = 1;
          fm[x + 2][y + 3] = 1;
          fm[x + 2][y + 4] = 1;
        }
      }
      else if (dir == 4)
      {
        for (int iy = y - 2; iy <= y + 2; iy++)
        {
          for (int ix = x - 6; ix <= x - 2; ix++)
          {
            if (fm[ix][iy] == 2 || fm[ix][iy] == 11)
              return 1;
          }
        }

        for (int iy = y - 2; iy <= y + 2; iy++)
        {
          for (int ix = x - 6; ix <= x - 2; ix++)
          {
            if ((ix == x - 3 || ix == x - 5) && (iy == y - 1 || iy == y + 1))
            {
              fm[ix][iy] = 2;
            }
            else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
              fm[ix][iy] = 11;
          }
        }

        if (DF < 182 && DL0 < 182 && DR0 < 182)
        {
          fm[x - 6][y] = 1;
          fm[x - 6][y - 1] = 1;
          fm[x - 6][y - 2] = 1;
          fm[x - 6][y + 1] = 1;
          fm[x - 6][y + 2] = 1;
        }
        if (DL0 < 182 && DR0 > 182)
        {
          fm[x - 6][y] = 1;
          fm[x - 6][y + 1] = 1;
          fm[x - 6][y + 2] = 1;
        }
        if (DR0 < 182 && DL0 > 182)
        {
          fm[x - 6][y] = 1;
          fm[x - 6][y - 1] = 1;
          fm[x - 6][y - 2] = 1;
        }

        if (DR001 < 160 && DR102 < 160)
        {
          fm[x - 2][y - 2] = 1;
          fm[x - 3][y - 2] = 1;
          fm[x - 4][y - 2] = 1;
          fm[x - 5][y - 2] = 1;
          fm[x - 6][y - 2] = 1;
        }
        if (DR001 < 160 && DR102 > 160)
        {
          fm[x - 4][y - 2] = 1;
          fm[x - 5][y - 2] = 1;
          fm[x - 6][y - 2] = 1;
        }
        if (DR001 > 160 && DR102 < 160)
        {
          fm[x - 2][y - 2] = 1;
          fm[x - 3][y - 2] = 1;
          fm[x - 4][y - 2] = 1;
        }

        if (DL001 < 160 && DL102 < 160)
        {
          fm[x - 2][y + 2] = 1;
          fm[x - 3][y + 2] = 1;
          fm[x - 4][y + 2] = 1;
          fm[x - 5][y + 2] = 1;
          fm[x - 6][y + 2] = 1;
        }
        if (DL001 < 160 && DL102 > 160)
        {
          fm[x - 4][y + 2] = 1;
          fm[x - 5][y + 2] = 1;
          fm[x - 6][y + 2] = 1;
        }
        if (DL001 > 160 && DL102 < 160)
        {
          fm[x - 2][y + 2] = 1;
          fm[x - 3][y + 2] = 1;
          fm[x - 4][y + 2] = 1;
        }
      }
      answer = 1;
    }
    else if (b_recL == 0 && b_recM >= 0 && b_recR > 0 && DL0 < 65 && x % 4 == 0 && y % 4 == 0)
    {
      // printf("there is a black hole in front & there is a wall on left\n");
      if (dir == 1)
      {
        for (int iy = y - 6; iy <= y - 2; iy++)
        {
          for (int ix = x - 2; ix <= x + 2; ix++)
          {
            if (fm[ix][iy] == 2 || fm[ix][iy] == 11)
              return 1;
          }
        }

        for (int iy = y - 6; iy <= y - 2; iy++)
        {
          for (int ix = x - 2; ix <= x + 2; ix++)
          {
            if ((ix == x - 1 || ix == x + 1) && (iy == y - 3 || iy == y - 5))
            {
              fm[ix][iy] = 2;
            }
            else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
              fm[ix][iy] = 11;
          }
        }

        if (DF < 182 && DL0 < 182 && DR0 < 182)
        {
          fm[x][y - 6] = 1;
          fm[x - 1][y - 6] = 1;
          fm[x - 2][y - 6] = 1;
          fm[x + 1][y - 6] = 1;
          fm[x + 2][y - 6] = 1;
        }
        if (DL0 < 182 && DR0 > 182)
        {
          fm[x][y - 6] = 1;
          fm[x - 1][y - 6] = 1;
          fm[x - 2][y - 6] = 1;
        }
        if (DR0 < 182 && DL0 > 182)
        {
          fm[x][y - 6] = 1;
          fm[x + 1][y - 6] = 1;
          fm[x + 2][y - 6] = 1;
        }

        if (DR001 < 160 && DR102 < 160)
        {
          fm[x + 2][y - 2] = 1;
          fm[x + 2][y - 3] = 1;
          fm[x + 2][y - 4] = 1;
          fm[x + 2][y - 5] = 1;
          fm[x + 2][y - 6] = 1;
        }
        if (DR001 < 160 && DR102 > 160)
        {
          fm[x + 2][y - 4] = 1;
          fm[x + 2][y - 5] = 1;
          fm[x + 2][y - 6] = 1;
        }
        if (DR001 > 160 && DR102 < 160)
        {
          fm[x + 2][y - 2] = 1;
          fm[x + 2][y - 3] = 1;
          fm[x + 2][y - 4] = 1;
        }

        if (DL001 < 160 && DL102 < 160)
        {
          fm[x - 2][y - 2] = 1;
          fm[x - 2][y - 3] = 1;
          fm[x - 2][y - 4] = 1;
          fm[x - 2][y - 5] = 1;
          fm[x - 2][y - 6] = 1;
        }
        if (DL001 < 160 && DL102 > 160)
        {
          fm[x - 2][y - 4] = 1;
          fm[x - 2][y - 5] = 1;
          fm[x - 2][y - 6] = 1;
        }
        if (DL001 > 160 && DL102 < 160)
        {
          fm[x - 2][y - 2] = 1;
          fm[x - 2][y - 3] = 1;
          fm[x - 2][y - 4] = 1;
        }
      }
      else if (dir == 2)
      {
        for (int iy = y - 2; iy <= y + 2; iy++)
        {
          for (int ix = x + 2; ix <= x + 6; ix++)
          {
            if (fm[ix][iy] == 2 || fm[ix][iy] == 11)
              return 1;
          }
        }
        for (int iy = y - 2; iy <= y + 2; iy++)
        {
          for (int ix = x + 2; ix <= x + 6; ix++)
          {
            if ((ix == x + 3 || ix == x + 5) && (iy == y - 1 || iy == y + 1))
            {
              fm[ix][iy] = 2;
            }
            else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
              fm[ix][iy] = 11;
          }
        }

        if (DF < 182 && DL0 < 182 && DR0 < 182)
        {
          fm[x + 6][y] = 1;
          fm[x + 6][y - 1] = 1;
          fm[x + 6][y - 2] = 1;
          fm[x + 6][y + 1] = 1;
          fm[x + 6][y + 2] = 1;
        }
        if (DL0 < 182 && DR0 > 182)
        {
          fm[x + 6][y] = 1;
          fm[x + 6][y - 1] = 1;
          fm[x + 6][y - 2] = 1;
        }
        if (DR0 < 182 && DL0 > 182)
        {
          fm[x + 6][y] = 1;
          fm[x + 6][y + 1] = 1;
          fm[x + 6][y + 2] = 1;
        }

        if (DR001 < 160 && DR102 < 160)
        {
          fm[x + 2][y + 2] = 1;
          fm[x + 3][y + 2] = 1;
          fm[x + 4][y + 2] = 1;
          fm[x + 5][y + 2] = 1;
          fm[x + 6][y + 2] = 1;
        }
        if (DR001 < 160 && DR102 > 160)
        {
          fm[x + 4][y + 2] = 1;
          fm[x + 5][y + 2] = 1;
          fm[x + 6][y + 2] = 1;
        }
        if (DR001 > 160 && DR102 < 160)
        {
          fm[x + 2][y + 2] = 1;
          fm[x + 3][y + 2] = 1;
          fm[x + 4][y + 2] = 1;
        }

        if (DL001 < 160 && DL102 < 160)
        {
          fm[x + 2][y - 2] = 1;
          fm[x + 3][y - 2] = 1;
          fm[x + 4][y - 2] = 1;
          fm[x + 5][y - 2] = 1;
          fm[x + 6][y - 2] = 1;
        }
        if (DL001 < 160 && DL102 > 160)
        {
          fm[x + 4][y - 2] = 1;
          fm[x + 5][y - 2] = 1;
          fm[x + 6][y - 2] = 1;
        }
        if (DL001 > 160 && DL102 < 160)
        {
          fm[x + 2][y - 2] = 1;
          fm[x + 3][y - 2] = 1;
          fm[x + 4][y - 2] = 1;
        }
      }
      else if (dir == 3)
      {
        for (int iy = y + 2; iy <= y + 6; iy++)
        {
          for (int ix = x - 2; ix <= x + 2; ix++)
          {
            if (fm[ix][iy] == 2 || fm[ix][iy] == 11)
              return 1;
          }
        }
        for (int iy = y + 2; iy <= y + 6; iy++)
        {
          for (int ix = x - 2; ix <= x + 2; ix++)
          {
            if ((ix == x + 1 || ix == x - 1) && (iy == y + 3 || iy == y + 5))
            {
              fm[ix][iy] = 2;
            }
            else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
              fm[ix][iy] = 11;
          }
        }

        if (DF < 182 && DL0 < 182 && DR0 < 182)
        {
          fm[x][y + 6] = 1;
          fm[x - 1][y + 6] = 1;
          fm[x - 2][y + 6] = 1;
          fm[x + 1][y + 6] = 1;
          fm[x + 2][y + 6] = 1;
        }
        if (DL0 < 182 && DR0 > 182)
        {
          fm[x][y + 6] = 1;
          fm[x + 1][y + 6] = 1;
          fm[x + 2][y + 6] = 1;
        }
        if (DR0 < 182 && DL0 > 182)
        {
          fm[x][y + 6] = 1;
          fm[x - 1][y + 6] = 1;
          fm[x - 2][y + 6] = 1;
        }

        if (DR001 < 160 && DR102 < 160)
        {
          fm[x - 2][y + 2] = 1;
          fm[x - 2][y + 3] = 1;
          fm[x - 2][y + 4] = 1;
          fm[x - 2][y + 5] = 1;
          fm[x - 2][y + 6] = 1;
        }
        if (DR001 < 160 && DR102 > 160)
        {
          fm[x - 2][y + 4] = 1;
          fm[x - 2][y + 5] = 1;
          fm[x - 2][y + 6] = 1;
        }
        if (DR001 > 160 && DR102 < 160)
        {
          fm[x - 2][y + 2] = 1;
          fm[x - 2][y + 3] = 1;
          fm[x - 2][y + 4] = 1;
        }

        if (DL001 < 160 && DL102 < 160)
        {
          fm[x + 2][y + 2] = 1;
          fm[x + 2][y + 3] = 1;
          fm[x + 2][y + 4] = 1;
          fm[x + 2][y + 5] = 1;
          fm[x + 2][y + 6] = 1;
        }
        if (DL001 < 160 && DL102 > 160)
        {
          fm[x + 2][y + 4] = 1;
          fm[x + 2][y + 5] = 1;
          fm[x + 2][y + 6] = 1;
        }
        if (DL001 > 160 && DL102 < 160)
        {
          fm[x + 2][y + 2] = 1;
          fm[x + 2][y + 3] = 1;
          fm[x + 2][y + 4] = 1;
        }
      }
      else if (dir == 4)
      {
        for (int iy = y - 2; iy <= y + 2; iy++)
        {
          for (int ix = x - 6; ix <= x - 2; ix++)
          {
            if (fm[ix][iy] == 2 || fm[ix][iy] == 11)
              return 1;
          }
        }

        for (int iy = y - 2; iy <= y + 2; iy++)
        {
          for (int ix = x - 6; ix <= x - 2; ix++)
          {
            if ((ix == x - 3 || ix == x - 5) && (iy == y - 1 || iy == y + 1))
            {
              fm[ix][iy] = 2;
            }
            else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
              fm[ix][iy] = 11;
          }
        }

        if (DF < 182 && DL0 < 182 && DR0 < 182)
        {
          fm[x - 6][y] = 1;
          fm[x - 6][y - 1] = 1;
          fm[x - 6][y - 2] = 1;
          fm[x - 6][y + 1] = 1;
          fm[x - 6][y + 2] = 1;
        }
        if (DL0 < 182 && DR0 > 182)
        {
          fm[x - 6][y] = 1;
          fm[x - 6][y + 1] = 1;
          fm[x - 6][y + 2] = 1;
        }
        if (DR0 < 182 && DL0 > 182)
        {
          fm[x - 6][y] = 1;
          fm[x - 6][y - 1] = 1;
          fm[x - 6][y - 2] = 1;
        }

        if (DR001 < 160 && DR102 < 160)
        {
          fm[x - 2][y - 2] = 1;
          fm[x - 3][y - 2] = 1;
          fm[x - 4][y - 2] = 1;
          fm[x - 5][y - 2] = 1;
          fm[x - 6][y - 2] = 1;
        }
        if (DR001 < 160 && DR102 > 160)
        {
          fm[x - 4][y - 2] = 1;
          fm[x - 5][y - 2] = 1;
          fm[x - 6][y - 2] = 1;
        }
        if (DR001 > 160 && DR102 < 160)
        {
          fm[x - 2][y - 2] = 1;
          fm[x - 3][y - 2] = 1;
          fm[x - 4][y - 2] = 1;
        }

        if (DL001 < 160 && DL102 < 160)
        {
          fm[x - 2][y + 2] = 1;
          fm[x - 3][y + 2] = 1;
          fm[x - 4][y + 2] = 1;
          fm[x - 5][y + 2] = 1;
          fm[x - 6][y + 2] = 1;
        }
        if (DL001 < 160 && DL102 > 160)
        {
          fm[x - 4][y + 2] = 1;
          fm[x - 5][y + 2] = 1;
          fm[x - 6][y + 2] = 1;
        }
        if (DL001 > 160 && DL102 < 160)
        {
          fm[x - 2][y + 2] = 1;
          fm[x - 3][y + 2] = 1;
          fm[x - 4][y + 2] = 1;
        }
      }
      answer = 1;
    }
    else if (b_recL > 0 && b_recM >= 0 && b_recR == 0) // check
    {
      // printf("DL102=%3d   DL203=%3d   DR102=%3d   DR203=%3d \n", DL102, DL203, DR102, DR203);
      // printf("there is a black hole in left side\n");
      if (dir == 1)
      {
        for (int iy = y - 6; iy <= y - 2; iy++)
        {
          for (int ix = x - 4; ix <= x; ix++)
          {
            if (fm[ix][iy] == 2 || fm[ix][iy] == 11)
              return 1;
          }
        }
        for (int iy = y - 6; iy <= y - 2; iy++)
        {
          for (int ix = x - 4; ix <= x; ix++)
          {
            if ((ix == x - 1 || ix == x - 3) && (iy == y - 3 || iy == y - 5))
            {
              fm[ix][iy] = 2;
            }
            else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
              fm[ix][iy] = 11;
          }
        }
        if (DF < 190 && DL0 < 190 && DL1 < 190)
        {
          fm[x][y - 6] = 1;
          fm[x - 1][y - 6] = 1;
          fm[x - 2][y - 6] = 1;
          fm[x - 3][y - 6] = 1;
          fm[x - 4][y - 6] = 1;
        }
        if (DL0 < 190 && DL1 > 190)
        {
          fm[x][y - 6] = 1;
          fm[x - 1][y - 6] = 1;
          fm[x - 2][y - 6] = 1;
        }
        if (DL1 < 190 && DL0 > 190)
        {
          fm[x - 2][y - 6] = 1;
          fm[x - 3][y - 6] = 1;
          fm[x - 4][y - 6] = 1;
        }

        if (DL102 < 182 && DL203 < 182)
        {
          fm[x - 4][y - 2] = 1;
          fm[x - 4][y - 3] = 1;
          fm[x - 4][y - 4] = 1;
          fm[x - 4][y - 5] = 1;
          fm[x - 4][y - 6] = 1;
        }
        if (DL102 < 182 && DL203 > 182)
        {
          fm[x - 4][y - 4] = 1;
          fm[x - 4][y - 5] = 1;
          fm[x - 4][y - 6] = 1;
        }
        if (DL102 > 182 && DL203 < 182)
        {
          fm[x - 4][y - 2] = 1;
          fm[x - 4][y - 3] = 1;
          fm[x - 4][y - 4] = 1;
        }
      }
      else if (dir == 2)
      {
        for (int iy = y - 4; iy <= y; iy++)
        {
          for (int ix = x + 2; ix <= x + 6; ix++)
          {
            if (fm[ix][iy] == 2 || fm[ix][iy] == 11)
              return 1;
          }
        }

        for (int iy = y - 4; iy <= y; iy++)
        {
          for (int ix = x + 2; ix <= x + 6; ix++)
          {
            if ((ix == x + 3 || ix == x + 5) && (iy == y - 1 || iy == y - 3))
            {
              fm[ix][iy] = 2;
            }
            else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
              fm[ix][iy] = 11;
          }
        }
        if (DF < 190 && DL0 < 190 && DL1 < 190)
        {
          fm[x + 6][y] = 1;
          fm[x + 6][y - 1] = 1;
          fm[x + 6][y - 2] = 1;
          fm[x + 6][y - 3] = 1;
          fm[x + 6][y - 4] = 1;
        }
        if (DL0 < 190 && DL1 > 190)
        {
          fm[x + 6][y] = 1;
          fm[x + 6][y - 1] = 1;
          fm[x + 6][y - 2] = 1;
        }
        if (DL1 < 190 && DL0 > 190)
        {
          fm[x + 6][y - 2] = 1;
          fm[x + 6][y - 3] = 1;
          fm[x + 6][y - 4] = 1;
        }

        if (DL102 < 182 && DL203 < 182)
        {
          fm[x + 2][y - 4] = 1;
          fm[x + 3][y - 4] = 1;
          fm[x + 4][y - 4] = 1;
          fm[x + 5][y - 4] = 1;
          fm[x + 6][y - 4] = 1;
        }
        if (DL102 < 182 && DL203 > 182)
        {
          fm[x + 4][y - 4] = 1;
          fm[x + 5][y - 4] = 1;
          fm[x + 6][y - 4] = 1;
        }
        if (DL102 > 182 && DL203 < 182)
        {
          fm[x + 2][y - 4] = 1;
          fm[x + 3][y - 4] = 1;
          fm[x + 4][y - 4] = 1;
        }
      }
      else if (dir == 3)
      {
        for (int iy = y + 2; iy <= y + 6; iy++)
        {
          for (int ix = x; ix <= x + 4; ix++)
          {
            if (fm[ix][iy] == 2 || fm[ix][iy] == 11)
              return 1;
          }
        }

        for (int iy = y + 2; iy <= y + 6; iy++)
        {
          for (int ix = x; ix <= x + 4; ix++)
          {
            if ((ix == x + 1 || ix == x + 3) && (iy == y + 3 || iy == y + 5))
            {
              fm[ix][iy] = 2;
            }
            else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
              fm[ix][iy] = 11;
          }
        }
        if (DF < 190 && DL0 < 190 && DL1 < 190)
        {
          fm[x][y + 6] = 1;
          fm[x + 1][y + 6] = 1;
          fm[x + 2][y + 6] = 1;
          fm[x + 3][y + 6] = 1;
          fm[x + 4][y + 6] = 1;
        }
        if (DL0 < 190 && DL1 > 190)
        {
          fm[x][y + 6] = 1;
          fm[x + 1][y + 6] = 1;
          fm[x + 2][y + 6] = 1;
        }
        if (DL1 < 190 && DL0 > 190)
        {
          fm[x + 2][y + 6] = 1;
          fm[x + 3][y + 6] = 1;
          fm[x + 4][y + 6] = 1;
        }

        if (DL102 < 182 && DL203 < 182)
        {
          fm[x + 4][y + 2] = 1;
          fm[x + 4][y + 3] = 1;
          fm[x + 4][y + 4] = 1;
          fm[x + 4][y + 5] = 1;
          fm[x + 4][y + 6] = 1;
        }
        if (DL102 < 182 && DL203 > 182)
        {
          fm[x + 4][y + 4] = 1;
          fm[x + 4][y + 5] = 1;
          fm[x + 4][y + 6] = 1;
        }
        if (DL102 > 182 && DL203 < 182)
        {
          fm[x + 4][y + 2] = 1;
          fm[x + 4][y + 3] = 1;
          fm[x + 4][y + 4] = 1;
        }
      }
      else if (dir == 4)
      {
        for (int iy = y; iy <= y + 4; iy++)
        {
          for (int ix = x - 6; ix <= x - 2; ix++)
          {
            if (fm[ix][iy] == 2 || fm[ix][iy] == 11)
              return 1;
          }
        }

        for (int iy = y; iy <= y + 4; iy++)
        {
          for (int ix = x - 6; ix <= x - 2; ix++)
          {
            if ((ix == x - 3 || ix == x - 5) && (iy == y + 1 || iy == y + 3))
            {
              fm[ix][iy] = 2;
            }
            else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
              fm[ix][iy] = 11;
          }
        }
        if (DF < 190 && DL0 < 190 && DL1 < 190)
        {
          fm[x - 6][y] = 1;
          fm[x - 6][y + 1] = 1;
          fm[x - 6][y + 2] = 1;
          fm[x - 6][y + 3] = 1;
          fm[x - 6][y + 4] = 1;
        }
        if (DL0 < 190 && DL1 > 190)
        {
          fm[x - 6][y] = 1;
          fm[x - 6][y + 1] = 1;
          fm[x - 6][y + 2] = 1;
        }
        if (DL1 < 190 && DL0 > 190)
        {
          fm[x - 6][y + 2] = 1;
          fm[x - 6][y + 3] = 1;
          fm[x - 6][y + 4] = 1;
        }

        if (DL102 < 182 && DL203 < 182)
        {
          fm[x - 2][y + 4] = 1;
          fm[x - 3][y + 4] = 1;
          fm[x - 4][y + 4] = 1;
          fm[x - 5][y + 4] = 1;
          fm[x - 6][y + 4] = 1;
        }
        if (DL102 < 182 && DL203 > 182)
        {
          fm[x - 4][y + 4] = 1;
          fm[x - 5][y + 4] = 1;
          fm[x - 6][y + 4] = 1;
        }
        if (DL102 > 182 && DL203 < 182)
        {
          fm[x - 2][y + 4] = 1;
          fm[x - 3][y + 4] = 1;
          fm[x - 4][y + 4] = 1;
        }
      }
      answer = 1;
    }
    else if (b_recL == 0 && b_recM >= 0 && b_recR > 0) // check
    {
      // printf("there is a black hole in right side\n");
      // printf("DL102=%3d   DL203=%3d   DR102=%3d   DR203=%3d \n", DL102, DL203, DR102, DR203);
      if (dir == 1)
      {
        for (int iy = y - 6; iy <= y - 2; iy++)
        {
          for (int ix = x; ix <= x + 4; ix++)
          {
            if (fm[ix][iy] == 2 || fm[ix][iy] == 11)
              return 1;
          }
        }

        for (int iy = y - 6; iy <= y - 2; iy++)
        {
          for (int ix = x; ix <= x + 4; ix++)
          {
            if ((ix == x + 1 || ix == x + 3) && (iy == y - 3 || iy == y - 5))
            {
              fm[ix][iy] = 2;
            }
            else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
              fm[ix][iy] = 11;
          }
        }
        if (DF < 190 && DR0 < 190 && DR1 < 190)
        {
          fm[x][y - 6] = 1;
          fm[x + 1][y - 6] = 1;
          fm[x + 2][y - 6] = 1;
          fm[x + 3][y - 6] = 1;
          fm[x + 4][y - 6] = 1;
        }
        if (DR0 < 190 && DR1 > 190)
        {
          fm[x][y - 6] = 1;
          fm[x + 1][y - 6] = 1;
          fm[x + 2][y - 6] = 1;
        }
        if (DR1 < 190 && DR0 > 190)
        {
          fm[x + 2][y - 6] = 1;
          fm[x + 3][y - 6] = 1;
          fm[x + 4][y - 6] = 1;
        }

        if (DR102 < 182 && DR203 < 182)
        {
          fm[x + 4][y - 2] = 1;
          fm[x + 4][y - 3] = 1;
          fm[x + 4][y - 4] = 1;
          fm[x + 4][y - 5] = 1;
          fm[x + 4][y - 6] = 1;
        }
        if (DR102 < 182 && DR203 > 182)
        {
          fm[x + 4][y - 4] = 1;
          fm[x + 4][y - 5] = 1;
          fm[x + 4][y - 6] = 1;
        }
        if (DR102 > 182 && DR203 < 182)
        {
          fm[x + 4][y - 2] = 1;
          fm[x + 4][y - 3] = 1;
          fm[x + 4][y - 4] = 1;
        }
      }
      else if (dir == 2)
      {
        for (int iy = y; iy <= y + 4; iy++)
        {
          for (int ix = x + 2; ix <= x + 6; ix++)
          {
            if (fm[ix][iy] == 2 || fm[ix][iy] == 11)
              return 1;
          }
        }

        for (int iy = y; iy <= y + 4; iy++)
        {
          for (int ix = x + 2; ix <= x + 6; ix++)
          {
            if ((ix == x + 3 || ix == x + 5) && (iy == y + 1 || iy == y + 3))
            {
              fm[ix][iy] = 2;
            }
            else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
              fm[ix][iy] = 11;
          }
        }

        if (DF < 190 && DR0 < 190 && DR1 < 190)
        {
          fm[x + 6][y] = 1;
          fm[x + 6][y + 1] = 1;
          fm[x + 6][y + 2] = 1;
          fm[x + 6][y + 3] = 1;
          fm[x + 6][y + 4] = 1;
        }
        if (DR0 < 190 && DR1 > 190)
        {
          fm[x + 6][y] = 1;
          fm[x + 6][y + 1] = 1;
          fm[x + 6][y + 2] = 1;
        }
        if (DR1 < 190 && DR0 > 190)
        {
          fm[x + 6][y + 2] = 1;
          fm[x + 6][y + 3] = 1;
          fm[x + 6][y + 4] = 1;
        }

        if (DR102 < 182 && DR203 < 182)
        {
          fm[x + 2][y + 4] = 1;
          fm[x + 3][y + 4] = 1;
          fm[x + 4][y + 4] = 1;
          fm[x + 5][y + 4] = 1;
          fm[x + 6][y + 4] = 1;
        }
        if (DR102 < 182 && DR203 > 182)
        {
          fm[x + 4][y + 4] = 1;
          fm[x + 5][y + 4] = 1;
          fm[x + 6][y + 4] = 1;
        }
        if (DR102 > 182 && DR203 < 182)
        {
          fm[x + 2][y + 4] = 1;
          fm[x + 3][y + 4] = 1;
          fm[x + 4][y + 4] = 1;
        }
      }
      else if (dir == 3)
      {
        for (int iy = y + 2; iy <= y + 6; iy++)
        {
          for (int ix = x - 4; ix <= x; ix++)
          {
            if (fm[ix][iy] == 2 || fm[ix][iy] == 11)
              return 1;
          }
        }

        for (int iy = y + 2; iy <= y + 6; iy++)
        {
          for (int ix = x - 4; ix <= x; ix++)
          {
            if ((ix == x - 3 || ix == x - 1) && (iy == y + 3 || iy == y + 5))
            {
              fm[ix][iy] = 2;
            }
            else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
              fm[ix][iy] = 11;
          }
        }

        if (DF < 190 && DR0 < 190 && DR1 < 190)
        {
          fm[x][y + 6] = 1;
          fm[x - 1][y + 6] = 1;
          fm[x - 2][y + 6] = 1;
          fm[x - 3][y + 6] = 1;
          fm[x - 4][y + 6] = 1;
        }
        if (DR0 < 190 && DR1 > 190)
        {
          fm[x][y + 6] = 1;
          fm[x - 1][y + 6] = 1;
          fm[x - 2][y + 6] = 1;
        }
        if (DR1 < 190 && DR0 > 190)
        {
          fm[x - 2][y + 6] = 1;
          fm[x - 3][y + 6] = 1;
          fm[x - 4][y + 6] = 1;
        }

        if (DR102 < 182 && DR203 < 182)
        {
          fm[x - 4][y + 2] = 1;
          fm[x - 4][y + 3] = 1;
          fm[x - 4][y + 4] = 1;
          fm[x - 4][y + 5] = 1;
          fm[x - 4][y + 6] = 1;
        }
        if (DR102 < 182 && DR203 > 182)
        {
          fm[x - 4][y + 4] = 1;
          fm[x - 4][y + 5] = 1;
          fm[x - 4][y + 6] = 1;
        }
        if (DR102 > 182 && DR203 < 182)
        {
          fm[x - 4][y + 2] = 1;
          fm[x - 4][y + 3] = 1;
          fm[x - 4][y + 4] = 1;
        }
      }
      else if (dir == 4)
      {
        for (int iy = y; iy <= y - 4; iy++)
        {
          for (int ix = x - 6; ix <= x - 2; ix++)
          {
            if (fm[ix][iy] == 2 || fm[ix][iy] == 11)
              return 1;
          }
        }

        for (int iy = y; iy <= y - 4; iy++)
        {
          for (int ix = x - 6; ix <= x - 2; ix++)
          {
            if ((ix == x - 3 || ix == x - 5) && (iy == y - 1 || iy == y - 3))
            {
              fm[ix][iy] = 2;
            }
            else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
              fm[ix][iy] = 11;
          }
        }
        if (DF < 190 && DR0 < 190 && DR1 < 190)
        {
          fm[x - 6][y] = 1;
          fm[x - 6][y - 1] = 1;
          fm[x - 6][y - 2] = 1;
          fm[x - 6][y - 3] = 1;
          fm[x - 6][y - 4] = 1;
        }
        if (DR0 < 190 && DR1 > 190)
        {
          fm[x - 6][y] = 1;
          fm[x - 6][y - 1] = 1;
          fm[x - 6][y - 2] = 1;
        }
        if (DR1 < 190 && DR0 > 190)
        {
          fm[x - 6][y - 2] = 1;
          fm[x - 6][y - 3] = 1;
          fm[x - 6][y - 4] = 1;
        }

        if (DR102 < 182 && DR203 < 182)
        {
          fm[x - 2][y - 4] = 1;
          fm[x - 3][y - 4] = 1;
          fm[x - 4][y - 4] = 1;
          fm[x - 5][y - 4] = 1;
          fm[x - 6][y - 4] = 1;
        }
        if (DR102 < 182 && DR203 > 182)
        {
          fm[x - 4][y - 4] = 1;
          fm[x - 5][y - 4] = 1;
          fm[x - 6][y - 4] = 1;
        }
        if (DR102 > 182 && DR203 < 182)
        {
          fm[x - 2][y - 4] = 1;
          fm[x - 3][y - 4] = 1;
          fm[x - 4][y - 4] = 1;
        }
      }
      answer = 1;
    }
  }

  if (mode == 2 && dir > 4)
  {
    int b_rec45r = 0, b_rec45l = 0;

    for (xh = 0; xh < 64; xh++)
    {
      red = wb_camera_image_get_red(image, width, xh, 10);
      green = wb_camera_image_get_green(image, width, xh, 10);
      blue = wb_camera_image_get_blue(image, width, xh, 10);
      if (b_hole_shadow || b_hole_org || b_hole_new)
      {
        if (xh <= 32)
          b_rec45l++;
        else if (xh >= 32)
          b_rec45r++;

        // printf(" b_rec45l=%3d  b_rec45r=%3d\n", b_rec45l, b_rec45r);
        if (((b_rec45l > b_rec45r && DR1 < 65) || (b_rec45l < b_rec45r && DL1 < 65) || (b_rec45r + b_rec45l >= 40)) && ((b_rec45l + 5 >= b_rec45r) || (b_rec45r + 5 >= b_rec45l)))
        {
          roll_str(-1);
          // printf(" b_rec45l=%3d  b_rec45r=%3d\n", b_rec45l, b_rec45r);
          // printf("brec45 injaaaaa  dir=%3d  \n", dir);
          if (dir == 5)
          {

            for (int iy = y - 6; iy <= y - 2; iy++)
            {
              for (int ix = x + 2; ix <= x + 6; ix++)
              {
                if ((ix == x + 3 || ix == x + 5) && (iy == y - 3 || iy == y - 5))
                {
                  fm[ix][iy] = 2;
                }
                else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
                  fm[ix][iy] = 11;
              }
            }
          }
          else if (dir == 6)
          {

            for (int iy = y + 2; iy <= y + 6; iy++)
            {
              for (int ix = x + 2; ix <= x + 6; ix++)
              {
                if ((ix == x + 3 || ix == x + 5) && (iy == y + 3 || iy == y + 5))
                {
                  fm[ix][iy] = 2;
                }
                else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
                  fm[ix][iy] = 11;
              }
            }
          }
          else if (dir == 7)
          {

            for (int iy = y + 2; iy <= y + 6; iy++)
            {
              for (int ix = x - 6; ix <= x - 2; ix++)
              {
                if ((ix == x - 3 || ix == x - 5) && (iy == y + 3 || iy == y + 5))
                {
                  fm[ix][iy] = 2;
                }
                else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
                  fm[ix][iy] = 11;
              }
            }
          }
          else if (dir == 8)
          {
            // printf("hhhhhhHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHFFFFFFFFFFFFFFFRRRR");
            for (int iy = y - 6; iy <= y - 2; iy++)
            {
              for (int ix = x - 6; ix <= x - 2; ix++)
              {
                if ((ix == x - 3 || ix == x - 5) && (iy == y - 3 || iy == y - 5))
                {
                  fm[ix][iy] = 2;
                }
                else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
                  fm[ix][iy] = 11;
              }
            }
          }
          answer = 2;
          break;
        }
        else if (b_rec45r + 5 < b_rec45l)
        {
          roll_str(-1);
          // printf(" entering the new if of 45  \n");
          if (dir == 5)
          {
            for (int iy = yRoll - 6; iy <= yRoll - 2; iy++)
            {
              for (int ix = xRoll; ix <= xRoll + 4; ix++)
              {
                if ((ix == xRoll + 1 || ix == xRoll + 3) && (iy == yRoll - 3 || iy == yRoll - 5))
                {
                  fm[ix][iy] = 2;
                }
                else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
                  fm[ix][iy] = 11;
              }
            }
          }
          else if (dir == 6)
          {
            for (int iy = yRoll; iy <= yRoll + 4; iy++)
            {
              for (int ix = xRoll + 2; ix <= xRoll + 6; ix++)
              {
                if ((ix == xRoll + 3 || ix == xRoll + 5) && (iy == yRoll + 1 || iy == yRoll + 3))
                {
                  fm[ix][iy] = 2;
                }
                else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
                  fm[ix][iy] = 11;
              }
            }
          }
          else if (dir == 7)
          {
            for (int iy = yRoll + 2; iy <= yRoll + 6; iy++)
            {
              for (int ix = xRoll - 4; ix <= xRoll; ix++)
              {
                if ((ix == xRoll - 1 || ix == xRoll - 3) && (iy == yRoll + 3 || iy == yRoll + 5))
                {
                  fm[ix][iy] = 2;
                }
                else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
                  fm[ix][iy] = 11;
              }
            }
          }
          else if (dir == 8)
          {
            for (int iy = yRoll - 4; iy <= yRoll; iy++)
            {
              for (int ix = xRoll - 6; ix <= xRoll - 2; ix++)
              {
                if ((ix == xRoll - 5 || ix == xRoll - 3) && (iy == yRoll - 3 || iy == yRoll - 1))
                {
                  fm[ix][iy] = 2;
                }
                else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
                  fm[ix][iy] = 11;
              }
            }
          }
          answer = 2;
          break;
        }
        else if (b_rec45l + 5 < b_rec45r)
        {
          roll_str(-1);
          if (dir == 5)
          {
            for (int iy = yRoll - 4; iy <= yRoll; iy++)
            {
              for (int ix = xRoll + 2; ix <= xRoll + 6; ix++)
              {
                if ((ix == xRoll + 3 || ix == xRoll + 5) && (iy == yRoll - 1 || iy == yRoll - 3))
                {
                  fm[ix][iy] = 2;
                }
                else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
                  fm[ix][iy] = 11;
              }
            }
          }
          else if (dir == 6)
          {
            for (int iy = yRoll + 2; iy <= yRoll + 6; iy++)
            {
              for (int ix = xRoll; ix <= xRoll + 4; ix++)
              {
                if ((ix == xRoll + 1 || ix == xRoll + 3) && (iy == yRoll + 3 || iy == yRoll + 5))
                {
                  fm[ix][iy] = 2;
                }
                else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
                  fm[ix][iy] = 11;
              }
            }
          }
          else if (dir == 7)
          {
            for (int iy = yRoll; iy <= yRoll + 4; iy++)
            {
              for (int ix = xRoll - 6; ix <= xRoll - 2; ix++)
              {
                if ((ix == xRoll - 5 || ix == xRoll - 3) && (iy == yRoll + 1 || iy == yRoll + 3))
                {
                  fm[ix][iy] = 2;
                }
                else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
                  fm[ix][iy] = 11;
              }
            }
          }
          else if (dir == 8)
          {
            for (int iy = yRoll - 2; iy <= yRoll - 6; iy++)
            {
              for (int ix = xRoll - 4; ix <= xRoll; ix++)
              {
                if ((ix == xRoll - 1 || ix == xRoll - 3) && (iy == yRoll - 3 || iy == yRoll - 5))
                {
                  fm[ix][iy] = 2;
                }
                else if (fm[ix][iy] == 0 && fm[ix][iy] != 1)
                  fm[ix][iy] = 11;
              }
            }
          }
          answer = 2;
          break;
        }
      }
    }
  }
  return answer;
}

void colors()
{
  int counter = 0;
  int color = 0;
  const unsigned char *image = wb_camera_get_image(cameraF);
  int width = wb_camera_get_width(cameraF);
  if (x % 4 == 0 && y % 4 == 0)
  {
    for (xh = 15; xh < 45; xh++)
    {
      red = wb_camera_image_get_red(image, width, xh, 25);
      green = wb_camera_image_get_green(image, width, xh, 25);
      blue = wb_camera_image_get_blue(image, width, xh, 25);
      // printf("  red = %3d     green = %3d     blue = %3d     \n", red, green, blue);
      if (((red >= 41 && red <= 51) && (green >= 41 && green <= 51) && (blue >= 227 && blue <= 237)) || ((red >= 9 && red <= 19) && (green >= 9 && green <= 19) && (blue >= 45 && blue <= 55))) // BLUE
      {
        counter++;
        // BlueCount = 1;
        if (counter == 30)
          color = 6;
      }
      else if (((red >= 102 && red < 112) && (green >= 41 && green <= 51) && (blue >= 180 && blue <= 190)) || ((red >= 18 && red <= 28) && (green >= 9 && green <= 19) && (blue >= 31 && blue <= 41))) // PURPLE
      {
        counter++;
        // PurpleCount = 1;
        if (counter == 30)
          color = 7;
      }
      else if (((red >= 228 && red <= 238) && (green >= 41 && green < 51) && (blue >= 41 && blue < 51)) || (((red >= 44 && red <= 54) && (green >= 9 && green <= 19) && (blue >= 9 && blue <= 19)))) // RED
      {
        counter++;
        // RedCount = 1;
        if (counter == 30)
          color = 8;
      }
      else if (((red >= 19 && red <= 29) && (green >= 220 && green <= 230) && (blue >= 19 && blue <= 29)) || ((red >= 3 && red <= 13) && (green >= 41 && green <= 51) && (blue >= 3 && blue <= 13))) // GREEN
      {
        counter++;
        // GreenCount = 1;
        if (counter == 30)
          color = 9;
      }
      else if (((red >= 161 && red <= 171) && (green >= 127 && green <= 137) && (blue >= 69 && blue <= 79)) || ((red >= 27 && red <= 37) && (green >= 22 && green <= 32) && (blue >= 13 && blue <= 23))) // SWAMP
      {
        counter++;
        if (counter == 30)
          color = 3;
      }

      else if (red != green && red != blue && color == 0 && !darkblue) // GRAY
      {
        color = 4;
      }
    }
  }

  // for (xh2 = 24; xh2 <= 44; xh2++)
  // {
  //   red = wb_camera_image_get_red(image, width, xh, 7);
  //   green = wb_camera_image_get_green(image, width, xh, 7);
  //   blue = wb_camera_image_get_blue(image, width, xh, 7);

  //   if (color == 3)
  //   {
  //     if ((red >= 161 && red <= 171) && (green >= 127 && green <= 137) && (blue >= 69 && blue <= 79)) // SWAMP
  //     {
  //       color = 0;
  //       isBeforeSwamp = true;
  //       if (isBeforeSwamp && isMovingForward)
  //       {
  //         color = 3;
  //         printf("COLOR = %3d\n", color);
  //       }
  //       break;
  //     }
  //   }
  //   // else if (color == 4)
  //   // {
  //   //   if ((red > 30 && red < 60) && (green > 30 && green < 60) && (blue > 50 && blue < 60)) // GRAY
  //   //   {
  //   //     color = 0;
  //   //     break;
  //   //   }
  //   // }
  //   else if (color == 6)
  //   {
  //     if ((red >= 41 && red <= 51) && (green >= 41 && green <= 51) && (blue >= 227 && blue <= 237)) // BLUE
  //     {
  //       color = 0;
  //       break;
  //     }
  //   }
  //   else if (color == 7)
  //   {
  //     if ((red >= 102 && red < 112) && (green >= 41 && green <= 51) && (blue >= 180 && blue <= 190))
  //     {
  //       color = 0;
  //       break;
  //     }
  //   }
  //   else if (color == 8)
  //   {
  //     if ((red >= 228 && red <= 238) && (green >= 41 && green < 51) && (blue >= 41 && blue < 51)) // RED
  //     {
  //       color = 0;
  //       break;
  //     }
  //   }
  //   else if (color == 9)
  //   {
  //     if ((red >= 19 && red <= 29) && (green >= 220 && green <= 230) && (blue >= 19 && blue <= 29)) // GREEN
  //     {
  //       color = 0;
  //       break;
  //     }
  //   }
  // }

  if (color != 0)
  {
    fm[x - 1][y - 1] = color;
    fm[x - 1][y + 1] = color;
    fm[x + 1][y - 1] = color;
    fm[x + 1][y + 1] = color;
  }

  // printf(" cooooooooolooooooooooooor == %d   \n", color);
}