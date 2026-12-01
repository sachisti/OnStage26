#include <Arduino.h>
#include <string.h>
#include <math.h>
#include <stdint.h>

#include <stdlib.h>
#include <vector>
#include <thread>

#include "node_lidar.h"
#include "lidar_data_processing.h"
#include "point_cloud_optimize.h"
#include "lidar_information.h"

#include "config.h"

#define ROZMER 240              // 240 zodpoveda 2.5 x 2.5 cm polickam na ploche 3x3 metre
#define POLROZMER 120
#define DOMETRA 40

static int OTOC_LIDAR[3] = {126, 126, 126 };          // korekcia namontovania lidaru (not needed for localization)


using namespace std;

node_lidar_t node_lidar;

volatile float rx, ry;   // last detected robot location

node_lidar_t::~node_lidar_t(){
  	if(scan_node_buf)
	{
		delete[] scan_node_buf;
		scan_node_buf = NULL;
	}
	if (globalRecvBuffer)
	{
		delete[] globalRecvBuffer;
		globalRecvBuffer = NULL;
	}
	Serial.println("Turn off radar");
	//Serial2.close();
	node_lidar.lidar_status.lidar_ready = false;
	node_lidar.lidar_status.close_lidar = true;
	flushSerial();

}

void flushSerial()
{
	if (!node_lidar.lidar_status.isConnected){
		return;
	}
	
	size_t len = Serial2.available();
	
	if (len)
	{
		uint8_t *buffer = static_cast<uint8_t *>(alloca(len * sizeof(uint8_t)));
		size_t bytes_read = Serial2.readBytes(buffer, len);
	}

	delay(20);
}

bool lidar_state_judgment()
{
	static bool status_judge = false;     //Overall status assessment
	static bool lidar_flush = false;      //Has the radar activation command been issued?
	static bool wait_speed_right = false; //Has speed control information been obtained?
	static bool lidar_start_flag = false; //Radar feedback flag after issuing radar start command

	static uint64_t lidar_status_time = 0; //Time of receiving start or restart command

	if(node_lidar.lidar_status.lidar_ready != node_lidar.lidar_status.lidar_last_status || node_lidar.lidar_status.close_lidar)
	{
		Serial.println("State switching");

		node_lidar.lidar_status.close_lidar = false;
		node_lidar.lidar_status.lidar_last_status = node_lidar.lidar_status.lidar_ready;

		lidar_flush = false;
		wait_speed_right = false;
		lidar_start_flag = false;

		lidar_status_time = millis();
		flushSerial();
	}
	if(node_lidar.lidar_status.lidar_trap_restart)
	{
		Serial.print("Restarting due to abnormal status");
    Serial.println(lidar_status_time);
		
		node_lidar.lidar_status.lidar_trap_restart = false;

		
		wait_speed_right = false;
		lidar_flush = false;
		lidar_start_flag = false;

		lidar_status_time = millis();
		Serial2.write(end_lidar, 4);
    //Serial.print("wrote "); Serial.print(end_lidar[0], HEX); Serial.print(end_lidar[1], HEX); Serial.print(end_lidar[2], HEX); Serial.println(end_lidar[3], HEX);
	}
	if(node_lidar.lidar_status.lidar_ready && !wait_speed_right)
	{
		
		if(millis() - lidar_status_time > 1000 && !lidar_flush)
		{
			switch (node_lidar.lidar_general_info.version)
			{
				case M1C1_Mini_v1:
					Serial.println("V1 version starts the radar");
					Serial2.write(start_lidar,4);
          //Serial.print("wrote "); Serial.print(start_lidar[0], HEX); Serial.print(start_lidar[1], HEX); Serial.print(start_lidar[2], HEX); Serial.println(start_lidar[3], HEX);
					wait_speed_right = true;
					break;
				
				case M1C1_Mini_v2:
					Serial.println("V2 X2 version launch radar");
					Serial2.write(start_lidar,4);
          //Serial.print("wrote "); Serial.print(start_lidar[0], HEX); Serial.print(start_lidar[1], HEX); Serial.print(start_lidar[2], HEX); Serial.println(start_lidar[3], HEX);
					wait_speed_right = true;
					break;
				
				case M1CT_TOF:
					Serial.println("TOF Radar activation");
					Serial2.write(start_lidar,4);
          //Serial.print("wrote "); Serial.print(start_lidar[0], HEX); Serial.print(start_lidar[1], HEX); Serial.print(start_lidar[2], HEX); Serial.println(start_lidar[3], HEX);
					if(!node_lidar.lidar_data_processing.wait_start_reply())
					{
						Serial.println("No startup feedback command read --> Send again");
						Serial2.write(start_lidar,4);
						//Serial.print("wrote "); Serial.print(start_lidar[0], HEX); Serial.print(start_lidar[1], HEX); Serial.print(start_lidar[2], HEX); Serial.println(start_lidar[3], HEX);
					}
					wait_speed_right = true;
					break;
				
				default:
					break;
			}
		}
		node_lidar.lidar_time.lidar_frequence_abnormal_time = millis();
		node_lidar.lidar_time.system_start_time = millis();
	}
	return wait_speed_right;
}

	node_info  local_buf[128];
	size_t     point_count = 128;
	node_info  local_scan[1000];
	size_t     scan_count = 0;
	int32_t   ans = RESULT_FAIL;

int read_once()
{	
	node_lidar.lidar_time.scan_time_record = millis();

		bool state_jugde = lidar_state_judgment();
		if(state_jugde)
		{
			point_count = 128;
			ans = node_lidar.lidar_data_processing.waitScanData(local_buf, point_count);
			if(!IS_OK(ans))
			{
				if(millis()-node_lidar.lidar_time.system_start_time > 3000 )
				{
					if(!node_lidar.lidar_status.lidar_restart_try)
					{
						Serial.println("Try restarting the radar");
						node_lidar.lidar_status.lidar_restart_try = true;
						node_lidar.lidar_status.lidar_trap_restart = true;
					}else{
						Serial.println("@@@Radar is stuck");
						node_lidar.lidar_status.lidar_abnormal_state |= 0x01;
						delayMicroseconds(100);
					}
				}	
			}else{
				node_lidar.lidar_status.lidar_restart_try = false;
				node_lidar.lidar_time.system_start_time = millis();
			}
			for (size_t pos = 0; pos < point_count; ++pos)
			{
				if (local_buf[pos].sync_flag & LIDAR_RESP_MEASUREMENT_SYNCBIT)
				{
					if ((local_scan[0].sync_flag & LIDAR_RESP_MEASUREMENT_SYNCBIT))
					{
						local_scan[0].stamp = local_buf[pos].stamp;
						local_scan[0].scan_frequence = local_buf[pos].scan_frequence;
		
						/*If the frequency anomaly exceeds 30 seconds, an abnormal state is triggered.*/
						if(node_lidar.lidar_general_info.version == M1CT_TOF)
						{
							if(local_scan[0].scan_frequence > 200 || local_scan[0].scan_frequence < 10)
							{
								if(millis()-node_lidar.lidar_time.lidar_frequence_abnormal_time > 30000)
								{
									node_lidar.lidar_status.lidar_abnormal_state |= 0x02;
								}
							}else{
								node_lidar.lidar_time.lidar_frequence_abnormal_time = millis();
							}
						}
						
						if((node_lidar.lidar_time.scan_time_current - node_lidar.lidar_time.scan_time_record) > 1000)
						{
							/*Serial.print("full----- count=");
              Serial.print(scan_count);
              Serial.print("time=");
              Serial.print(millis());
              Serial.print("frequence=");
              Serial.println(local_scan[0].scan_frequence); */
							node_lidar.lidar_time.scan_time_record = node_lidar.lidar_time.scan_time_current;
						}
						node_lidar.lidar_time.scan_start_time = node_lidar.lidar_time.tim_scan_start;
						node_lidar.lidar_time.scan_end_time = node_lidar.lidar_time.tim_scan_end;
						if(node_lidar.lidar_time.tim_scan_start != node_lidar.lidar_time.tim_scan_end)
						{
							node_lidar.lidar_time.tim_scan_start = node_lidar.lidar_time.tim_scan_end;
						}

						memcpy(node_lidar.scan_node_buf, local_scan, scan_count * sizeof(node_info));
						node_lidar.scan_node_count = scan_count;
						node_lidar.lidar_time.scan_time_current = millis();
					}
					scan_count = 0;
				}
				local_scan[scan_count++] = local_buf[pos];
				if (scan_count == _countof(local_scan))
				{
					scan_count -= 1;
				}
			}
		}
		else{
			flushSerial();
			delay(100);
		}
		
	return RESULT_OK;
}

/*Processing the latest radar data*/
void send_lidar_data(LaserScan &outscan)
{
	size_t point_count = node_lidar.scan_node_count;

	if(point_count < MAX_SCAN_NODES && point_count > 0)
	{	
		//node_lidar.lidar_time.tim_scan_end = getTime();
		uint64_t scan_time = (node_lidar.lidar_time.scan_end_time - node_lidar.lidar_time.scan_start_time);

		//node_lidar.lidar_time.tim_scan_start = node_lidar.lidar_time.tim_scan_end -  scan_time ;

		node_lidar.lidar_block.lidar_zero_count = 0;


		outscan.config.angle_increment = (2.0*M_PI/point_count);
		outscan.config.min_angle = 0;
		outscan.config.max_angle = 2*M_PI;
		outscan.config.min_range = 0.10;
		outscan.config.max_range = 10.0; //10m
		outscan.config.scan_time =  static_cast<float>(scan_time * 1.0 / 1e9);
    outscan.config.time_increment = outscan.config.scan_time / (double)(point_count - 1);
		outscan.stamp = node_lidar.lidar_time.scan_start_time;
		//std::cout << "scantime:" << outscan.config.scan_time << "stamp:" << outscan.stamp << std::endl;
		//scan_msg->header.frame_id = node_lidar.lidar_general_info.frame_id;
		//scan_msg->header.stamp = ros::Time::now();

		if(node_lidar.lidar_status.isConnected)
		{
			//outscan.points.clear();
			float range = 0;
			float angle = 0.0;
			uint16_t intensity = 0;
			for (int i = 0; i < point_count; i++)
			{
				LaserPoint point;
				LaserPoint point_check;
				angle = static_cast<float>((node_lidar.scan_node_buf[i].angle_q6_checkbit >>
											LIDAR_RESP_MEASUREMENT_ANGLE_SHIFT) /64.0f);
				range = (node_lidar.scan_node_buf[i].distance_q2/1000.0f);
				intensity = node_lidar.scan_node_buf[i].sync_quality;

				if(node_lidar.scan_node_buf[i].exp_m == 1)
				{
					intensity = 255;
				}else{
					if(intensity >= 255)
					{
						intensity = 254;
					}
				}

				point_check.angle = angle;
				point_check.range = range;
				point_check.intensity = intensity;
				
				if(0 <= angle && angle <= 360){
					point.range = range;
					point.angle = angle;
					point.intensity = intensity;
				}else{
					point.range = 0.0;
					point.intensity = 0;
					point.angle = 0.0;
				}

				if(range < 0.1)
				{
					node_lidar.lidar_block.lidar_zero_count++;
				}

				if(range <= 0.15 && intensity <=65)
				{
					point.range = 0.0;
					point.intensity = 0;
				}
				outscan.points.push_back(point);
			}
			if(node_lidar.data_calibration)
			{
				//lidar_calibration(outscan);
			}

			node_lidar.optimize_lidar.lidar_blocked_judge(point_count);


			if (node_lidar.lidar_status.FilterEnable)
			{
				node_lidar.optimize_lidar.PointCloudFilter(&outscan);
			}


		}
	}
}

bool lidar_set_port()
{
	if (node_lidar.lidar_status.isConnected)
	{
		return true;
	}

	node_lidar.lidar_status.isConnected=true;
	delay(100);
  return true;
}

bool initialize()
{
	if(node_lidar.lidar_status.optimize_enable)
	{
		node_lidar.optimize_lidar.lidar_blocked_init();
	}

	switch (node_lidar.lidar_general_info.version)
	{
	case M1C1_Mini_v1:
		Serial.println("version M1C1_Mini_v1");
		node_lidar.lidar_data_processing.PackageSampleBytes = 2;
		break;

	case M1C1_Mini_v2:
		Serial.println("version M1C1_Mini_v2");
		node_lidar.lidar_data_processing.PackageSampleBytes = 3;
		node_lidar.lidar_general_info.m_intensities = true;
		break;

	case M1CT_Coin_Plus:
		Serial.println("version M1CT_Coin_Plus");
		node_lidar.lidar_data_processing.PackageSampleBytes = 3;
		break;
	
	case M1CT_TOF:
		Serial.println("version M1CT_TOF");
		node_lidar.lidar_data_processing.PackageSampleBytes = 3;
		node_lidar.lidar_general_info.m_intensities = true;
		break;
	
	default:
		break;
	}

	if(!lidar_set_port()){
		Serial.println("lidar_set_port wrong");
		return false;
	}

	node_lidar.scan_node_buf = new node_info[1000];
	node_lidar.globalRecvBuffer = new uint8_t[sizeof(node_packages)];
	return true;
}


void setup_lidar()
{	
  Serial2.setTX(4);
  Serial2.setRX(5);
  
  // RP2350 default UART buffer is too small for lidar frames
  // must increase or available() never reaches frame size
  Serial2.setFIFOSize(256);

  Serial2.begin(230400);

	bool ret_init = initialize();

	if(!ret_init){
		Serial.println("node_lidar init error");
		while (1);
    }
	node_lidar.lidar_status.lidar_ready = true;
	memset(local_scan, 0, sizeof(local_scan));
}

const double rk = 0.196;  // polomer kvetinaca

uint16_t policka[ROZMER * ROZMER];

int pocitadlo = 0;

void analyze_data_hough(LaserScan *scan)
{
  memset(policka, 0, 2 * ROZMER * ROZMER);
  int max_x,max_y,max_p=0;

  for (int i = 0; i < scan->points.size(); i++)
  {
		if ((scan->points[i].range < 0.35) || (scan->points[i].range > 3))
		  continue;
    double x = scan->points[i].range * sin(M_PI * (scan->points[i].angle + OTOC_LIDAR[cislo_robota]) / 180);
    double y = scan->points[i].range * cos(M_PI * (scan->points[i].angle + OTOC_LIDAR[cislo_robota]) / 180);

    int stare_ksx = -1000;
		int stare_ksy = -1000;

    int startx = POLROZMER + (DOMETRA * x + 0.5);
		int starty = POLROZMER + (DOMETRA * (y + rk) + 0.5);

		int bod_y = POLROZMER + (DOMETRA * y + 0.5);

    for (int beta = 0; beta < 360; beta += 3) // 7)
		{
      double ksx = x + rk * sin(M_PI * beta / 180);
			double ksy = y + rk * cos(M_PI * beta / 180);
			int ksx_int = POLROZMER + (DOMETRA * ksx + 0.5);
			int ksy_int = POLROZMER + (DOMETRA * ksy + 0.5);

			if ((stare_ksx == ksx_int) && (stare_ksy == ksy_int)) 
			  continue;

			if ((ksx_int == startx) && (ksy_int == starty) && (beta > 30))  // tento sme uz zapocitali na zaciatku
			  continue;

      stare_ksx = ksx_int;
			stare_ksy = ksy_int;

      if ((ksx_int >= 0) &&
			    (ksy_int >= 0) &&
			    (ksx_int < ROZMER) &&
					(ksy_int < ROZMER))
			{		 
	       for (int j = -1; j <= 1; j++)
				   for (int k = -1; k <= 1; k++)
					 {
						if ((ksx_int + k >= 0) &&
								(ksy_int + j >= 0) &&
								(ksx_int + k < ROZMER) &&
								(ksy_int + j < ROZMER))
						{	
							int delta = 3 - abs(j) - abs(k);

							int novy_pocet = policka[(ksy_int + j) * ROZMER + ksx_int + k];
							novy_pocet += delta;
							policka[(ksy_int + j) * ROZMER + ksx_int + k] = novy_pocet;

							if (novy_pocet > max_p)
							{
								max_p = novy_pocet;
								max_x = ksx_int + k;
								max_y = ksy_int + j;
							}
						}
					 }
			}
		}
  } 

	pocitadlo++;
	if (pocitadlo == 100)
	{
		Serial.print("["); Serial.print(max_x - POLROZMER); Serial.print(","); Serial.print(max_y - POLROZMER); Serial.print(",("); Serial.print(max_p); Serial.println(")]");
		pocitadlo = 0;
	}

}

#define MAX_SEG_COUNT 100
static int16_t s_start[MAX_SEG_COUNT];
static int16_t s_end[MAX_SEG_COUNT];
static int8_t seg_count;

#define MAX_POT_COUNT 10
static float pot_x[MAX_POT_COUNT];
static float pot_y[MAX_POT_COUNT];
static float pot_d[MAX_POT_COUNT];
static int16_t pot_c[MAX_POT_COUNT];
static int8_t pot_count;

#define TOLERANCE_IN_SEGMENT 0.04
#define TOLERANCE_IN_SEGMENT_AFTER_A_HOLE 0.06
#define MINIMUM_DISTANCE_CONSIDERED 0.20
#define MAXIMUM_RANGE_CONSIDERED 1.5
#define MAX_HOLE_ACCEPTED 7
#define MAX_EXPECTED_POT_WIDTH 0.41
#define MIN_EXPECTED_POT_WIDTH 0.20
#define POT_WIDTH_TOLERANCE 0.2  //0.05
#define POT_RADIUS 0.19
#define MAX_CONCAVE_POINTS_ACCEPTED 2
#define TWO_POTS_DISTANCE 1.5
#define MAX_TOLERATED_POTS_DIFFERENCE 0.4

void analyze_data(LaserScan *scan)
{
  int n = scan->points.size();
  seg_count = 0;
  
  float last_range = 0.0;
  s_start[seg_count] = 0;
  s_end[seg_count] = 0;
  int8_t in_segment = 0;
  int8_t special_case = 0;
  
  // in the first pass, we identify the continuous segments
  for (int i = 0; i < n; i++)
  {
    float range = scan->points[i].range;
    float change_from_last = fabsf(range - last_range);
    last_range = range;
    if (pocitadlo == 99) Serial.print(in_segment); 
    if ((range < MINIMUM_DISTANCE_CONSIDERED) || (range > MAXIMUM_RANGE_CONSIDERED))     // error, too near or too far
    {
      if (in_segment && (s_end[seg_count] - s_start[seg_count] > 1))         // if previous was ok segment, remember it, but do not start new one
        if (seg_count < MAX_SEG_COUNT) seg_count++;        
      in_segment = 0;
    }
    else if (!in_segment)                                                 // not error, but previously was error (starting a new one)
    {
      in_segment = 1;
            
      // but if the previous segment ended near where the new one is starting, just extend the previous one, do not start a new one
      if ((seg_count > 0) && 
          (fabsf(scan->points[s_end[seg_count - 1]].range - range) < TOLERANCE_IN_SEGMENT_AFTER_A_HOLE) &&
          (i - s_end[seg_count-1] <= MAX_HOLE_ACCEPTED))
        seg_count--;
      else 
        s_start[seg_count] = i;
        
      s_end[seg_count] = i;
    }
    else if (change_from_last <= TOLERANCE_IN_SEGMENT)             // not error, not even previously error, and in tolerance => extend current current segment
    {
      s_end[seg_count] = i;
    }
    else if (s_end[seg_count] - s_start[seg_count] > 1)     // not error, not previous error, but not in tolerance, previous was long enough => remeber it and start new one
    {
      seg_count++;
      s_start[seg_count] = i;     
      s_end[seg_count] = i;
    }
    else   // not error, not previous error, not in tolerance, previous segment was not long enough => forget previous, start from here again
    {
      s_start[seg_count] = i;     
      s_end[seg_count] = i;
    }
  }
  if (in_segment)   // if we finished last ray in segment and it was long enough, remember it
  {
    if (s_end[seg_count] - s_start[seg_count] > 1)
      if (seg_count < MAX_SEG_COUNT) seg_count++;
  }
  // special case if ray 0 is in the middle of some segment => merge the last segment to the first
  if ((seg_count > 1) && (s_start[0] == 0) && (s_end[seg_count - 1] == n - 1) && (fabsf(scan->points[s_start[0]].range - scan->points[s_end[seg_count - 1]].range) <= TOLERANCE_IN_SEGMENT))
  {
    s_start[0] = s_start[seg_count - 1];
    seg_count--;
    special_case = 1;
  }
  if (pocitadlo == 99) Serial.println();

  pot_count = 0;

  // now check all segments if they match the expectation (distance between the first and last point)
  for (int i = 0 ; i < seg_count; i++)
  {
    float x1 = scan->points[s_start[i]].range * sin(M_PI * (scan->points[s_start[i]].angle + OTOC_LIDAR[cislo_robota]) / 180);
    float y1 = scan->points[s_start[i]].range * cos(M_PI * (scan->points[s_start[i]].angle + OTOC_LIDAR[cislo_robota]) / 180);

    float x2 = scan->points[s_end[i]].range * sin(M_PI * (scan->points[s_end[i]].angle + OTOC_LIDAR[cislo_robota]) / 180);
    float y2 = scan->points[s_end[i]].range * cos(M_PI * (scan->points[s_end[i]].angle + OTOC_LIDAR[cislo_robota]) / 180);   

    float distance = sqrt((x1 - x2) * (x1 - x2) + (y1 - y2) * (y1 - y2));

    if (pocitadlo == 99) {
      Serial.print("{"); Serial.print(x1); Serial.print(","); Serial.print(y1); Serial.print(" - "); 
      Serial.print(x2); Serial.print(","); Serial.print(y2); Serial.print("; l="); Serial.print(distance); Serial.print(", d1="); 
      Serial.print(scan->points[s_start[i]].range); Serial.println("} ");
    }

    if ((distance < MAX_EXPECTED_POT_WIDTH) && (distance >= MIN_EXPECTED_POT_WIDTH))
    {
      // find nearest non-error value
      int16_t minindex = s_start[i];
      float minrange = scan->points[minindex].range;
      if (pocitadlo == 99) { Serial.print("comp "); Serial.print(i); }
      
      if ((special_case) && (i == 0))
      {
        if (pocitadlo == 99) { Serial.print(" spec ");}
        for (int j = s_start[i] + 1; j < n; j++)
        {
          if (pocitadlo == 99) { Serial.print(scan->points[j].range); }
          if ((scan->points[j].range >= MINIMUM_DISTANCE_CONSIDERED) &&
              (scan->points[j].range < minrange))
          {
             minindex = j;
             minrange = scan->points[j].range; 
             if (pocitadlo == 99) { Serial.print("+");}
          }
          if (pocitadlo == 99) { Serial.print("|");}
        }
        if (pocitadlo == 99) { Serial.print("|");}
        for (int j = 0; j < s_end[i]; j++)
        {
          if (pocitadlo == 99) { Serial.print(scan->points[j].range); }
          if ((scan->points[j].range >= MINIMUM_DISTANCE_CONSIDERED) &&
              (scan->points[j].range < minrange))
          {
             minindex = j;
             minrange = scan->points[j].range; 
             if (pocitadlo == 99) { Serial.print("+");}
          }
          if (pocitadlo == 99) { Serial.print("|");}
        }
      }
      else
      {
        if (pocitadlo == 99) { Serial.print(" norm ");}
        for (int j = s_start[i] + 1; j <= s_end[i]; j++)
        {
          if (pocitadlo == 99) { Serial.print(scan->points[j].range); }
          if ((scan->points[j].range >= MINIMUM_DISTANCE_CONSIDERED) &&
              (scan->points[j].range < minrange))
          {
             minindex = j;
             minrange = scan->points[j].range; 
             if (pocitadlo == 99) { Serial.print("+");}
          }
          if (pocitadlo == 99) { Serial.print("|");}
        }
      }

      if (pocitadlo == 99) Serial.println();

      // now we check the number of concave transitions - ideally a pot should have none!
      int16_t concave = 0;
      int j = s_start[i];
      float oldrange = scan->points[j].range;
      oldrange = roundf(oldrange * 100) / 100;
      while ((j != minindex) && (j != minindex - 1))
      {
        int k = j + 1;
        if (k == n) k = 0;
        float newrange = scan->points[k].range;
        newrange = roundf(newrange * 100) / 100;
        if (newrange >= MINIMUM_DISTANCE_CONSIDERED)
        {
          if (oldrange < newrange) 
          {
            if (pocitadlo == 99) { Serial.print(oldrange); Serial.print("<"); Serial.print(newrange); Serial.print(";"); }
            concave++;
          }
          oldrange = newrange;
        }
        j = k;
      }
      while (j != s_end[i])
      {
        int k = j + 1;
        if (k == n) k = 0;
        float newrange = scan->points[k].range;
        newrange = roundf(newrange * 100) / 100;
        if (newrange >= MINIMUM_DISTANCE_CONSIDERED)
        {
          if (oldrange > newrange) 
          {
            if (pocitadlo == 99) { Serial.print(oldrange); Serial.print(">"); Serial.print(newrange); Serial.print(";"); }
            concave++;
          }
          oldrange = newrange;
        }
        j = k;
      }

      if (pocitadlo == 99) { Serial.print("c:");Serial.print(concave);}

      if (concave <= MAX_CONCAVE_POINTS_ACCEPTED)
      {
        pot_c[pot_count] = concave;
        pot_x[pot_count] = (minrange + POT_RADIUS) * sin(M_PI * (scan->points[minindex].angle + OTOC_LIDAR[cislo_robota]) / 180);
        pot_y[pot_count] = (minrange + POT_RADIUS) * cos(M_PI * (scan->points[minindex].angle + OTOC_LIDAR[cislo_robota]) / 180);   
        pot_d[pot_count] = minrange + POT_RADIUS; 
        if (pot_count < MAX_POT_COUNT)
          pot_count++;
      }
    }
    // finally take the two pots with the lowest concave points score
    while (pot_count > 2)
    {
      int16_t maxc = 0;
      for (int j = 1; j < pot_count; j++)
      {
        if (pot_c[j] > pot_c[maxc]) maxc = j; 
      }
      pot_count--;
      if (maxc < pot_count)
      {
        pot_c[maxc] = pot_c[pot_count];
        pot_x[maxc] = pot_x[pot_count];
        pot_y[maxc] = pot_y[pot_count];
        pot_d[maxc] = pot_d[pot_count];
      }
    }
  }
  
  pocitadlo++;
  if (pocitadlo == 100)
  {
    Serial.println(":::");
    for (int i = 0; i < pot_count; i++)
    {
      Serial.print("["); Serial.print(pot_x[i]); Serial.print(","); Serial.print(pot_y[i]); Serial.print(",("); Serial.print(pot_d[i]); Serial.println(")]");
    }
    Serial.println("---");
    pocitadlo = 0;
  }

  // now finally estimate the robot position from the positions of two detected pots
  if (pot_count < 2) return; // sorry
  if (fabs(sqrt((pot_x[0] - pot_x[1]) * (pot_x[0] - pot_x[1]) + 
                (pot_y[0] - pot_y[1]) * (pot_y[0] - pot_y[1])) - TWO_POTS_DISTANCE) > MAX_TOLERATED_POTS_DIFFERENCE) return; 

  //calculate float rx1, ry1 and rx2, ry2 here...
  // https://chatgpt.com/share/6a1fa8bc-1978-83eb-b4f3-be87288bad42
  
  float px = pot_x[0];
  float py = pot_y[0];

  float u = pot_x[1] - pot_x[0];
  float v = pot_y[1] - pot_y[0];

  float dist = sqrtf(u * u + v * v);
  if (dist < 0.001f) return; // should not happen, but avoid division by zero

  // --- Possibility 1:
  // pot[0] is world pot A = (0, 0)
  // pot[1] is world pot B = (TWO_POTS_DISTANCE, 0)

  float c1 =  u / dist;
  float s1 = -v / dist;

  float rx1 = -(c1 * px - s1 * py);
  float ry1 = -(s1 * px + c1 * py);

  // --- Possibility 2:
  // pot[0] is world pot B = (TWO_POTS_DISTANCE, 0)
  // pot[1] is world pot A = (0, 0)

  float c2 = -u / dist;
  float s2 =  v / dist;

  float rx2 = TWO_POTS_DISTANCE - (c2 * px - s2 * py);
  float ry2 = -(s2 * px + c2 * py);

  if (ry1 >= 0)  // when the robots use localization coordinates, they are always in front of the pots
  {
    rx = rx1;
    ry = ry1;
  }
  else
  {
    rx = rx2;
    ry = ry2;
  }
  
  if (pocitadlo == 0)
  {
    Serial.print(" ---> ["); Serial.print(rx); Serial.print(" ,"); Serial.print(ry); Serial.println("]");
  }
}

void loop_lidar()
{
	while(1)
	{
   read_once();
		LaserScan scan;
		send_lidar_data(scan);
    
    analyze_data(&scan);
	}
}
