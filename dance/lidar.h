#ifndef _LIDAR_H_
#define _LIDAR_H_

void setup_lidar();
void loop_lidar();

extern volatile float rx, ry;   // last detected robot location

#endif
