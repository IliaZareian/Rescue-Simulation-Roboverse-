char fopc_type(int camera)
{
  if (camera == 11)
    printf("***   fops detected  on Right camera *** \n");
  else if (camera == 14)
    printf("***   fops detected  on Left camera ***** \n");

  const unsigned char *image = wb_camera_get_image(camera);
  int width = wb_camera_get_width(camera);
  int pixely = 0;
  white_pixel = 0;
  black_pixel = 0;

  for (int pixelx = 20; pixelx < 63; pixelx++) // ORGANIC PEROXIDE || FLAMMEBLE GAS
  {
    for (pixely = 20; pixely < 39; pixely++)
    {
      red = wb_camera_image_get_red(image, width, pixelx, pixely);
      green = wb_camera_image_get_green(image, width, pixelx, pixely);
      blue = wb_camera_image_get_blue(image, width, pixelx, pixely);

      if ((red == 0xCF) && (green == 0xC1) && (blue == 0x00) && vicData[x][y] == 0) // YELLOW
      {
        printf("injured by ORGANIC PEROXIDE  \n");
        send_supervisor('O');
        vicData[x][y] = 1;
      }
      else if ((red == 0xC5) && (green == 0) && (blue == 0x4f) && vicData[x][y] == 0) // RED
      {
        printf("injured by FLAMMEBLE GAS   \n");
        send_supervisor('F');
        vicData[x][y] = 1;
      }

      if(vicData[x][y] == 1)
        break;
    }
    if(vicData[x][y] == 1)
      break;
  }

  printf("fopc is complete \n");
  min_max_xy(camera);
  printf("blacknew=%3d   white=%3d \n", black_pixel, white_pixel);
  printf("xh=%d  yh=%d  centerx=%3d center_y=%3d  miny=%3d maxy=%3d _minx=%3d maxx=%3d whites=%3d blacks=%3d \n", xh, yh, center_x_b, center_y_b, miny_b, maxy_b, minx_b, maxx_b, white_pixel, black_pixel);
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
  }
  //  printf("blacknew=%3d   white=%3d \n", black_pixel, white_pixel);
  if (minx_b != 0 && minx_b != 63 && maxx_b != 0 && maxx_b != 63)
  {
    if (black_pixel > white_pixel && vicData[x][y] == 0 && black_pixel > 3)
    {
      go(0, 0);
      printf("injured by COROISIVE  \n");
      send_supervisor('C');

      vicData[x][y] = 1;
      go(0, 0);
      delay(2000);
    }
    else if (black_pixel < white_pixel && white_pixel > 3)
    {
      if (vicData[x][y] == 0)
      {
        printf("injured by poison \n");
        send_supervisor('P');

        vicData[x][y] = 1;
        go(0, 0);
        delay(2000);
        founded = 1;
      }
    }
    else
    {
      printf("nothing \n");
    }
  }
  else
  {
    printf("not complete\n");
    break_loop = 1;
  }
  return output;
}