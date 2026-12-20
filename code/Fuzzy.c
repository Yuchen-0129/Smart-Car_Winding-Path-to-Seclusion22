/*
 * Fuzzy.c
 *
 *  Created on: 2024年2月27日
 *      Author: xiaoming
 */

#include "Fuzzy.h"
#include "C_H.h"
#include "motor.h"
extern PID_Datatypedef SteerPIDdata;    //舵机的PID参数
#define H_Min   2
uint16 adcsum;
float Left_Speed_Co = 0.007, Right_Speed_Co = 0.007;   //0.6
///extern int BlueTooth_Flag;
void Data_Settings(void)           //参数赋值
{
  //图像参数
  //adcsum = 0;
  ImageStatus.MiddleLine = 39;//中线
  ImageStatus.TowPoint_Gain = 0.2;
  ImageStatus.TowPoint_Offset_Max = 5;
  ImageStatus.TowPoint_Offset_Min = -2;
  ImageStatus.TowPointAdjust_v = 160;
  ImageStatus.Det_all_k = 0.7;  //待定自动补线斜率
  ImageStatus.CirquePass = 'F';
  ImageStatus.IsCinqueOutIn = 'F';
  ImageStatus.CirqueOut = 'F';
  ImageStatus.CirqueOff = 'F';
  ImageStatus.Barn_Flag = 0;
  ImageStatus.straight_acc = 0;

  ImageStatus.TowPoint =24;           //前瞻  ///
  ImageStatus.Threshold_static = 70;   //静态阈值  40-80
  ImageStatus.Threshold_detach = 180;  //阳光算法  亮斑分离140-220
  ImageScanInterval = 2;               //扫边范围    上一行的边界+-ImageScanInterval  实际窗口还会按边线斜率自动加宽
  ImageScanInterval_Cross = 2;         //十字扫线范围
  ImageStatus.variance_acc = 25;       //直道检测
  SystemData.clrcle_num=0;
  ImageStatus.newblue_flag=0;
  SystemData.Stop = 1;                 //启动标志位

  //偏差初值给中线  否则第一帧出来之前舵机会按偏差-39往死里打
  ImageStatus.Det_True = ImageStatus.MiddleLine;
  ImageStatus.Det_True_f = (float)ImageStatus.MiddleLine;
  ImageStatus.Center_k = 0;
  ImageStatus.Frame_Count = 0;

  /**速度参数  原来速度写死在Control_Speed里  这几个成员一直是0**/
  SystemData.SpeedData.expectspeed = 180;     //基础速度  和原来写死的180一致
  SystemData.SpeedData.straight_speed = 200;  //直道速度
  SystemData.SpeedData.MinSpeed = 120;        //最低速度  弯道和元素降到这里
  SystemData.SpeedData.MaxSpeed = 200;        //最高速度
  SystemData.SpeedData.nowspeed = 0;
  SystemData.SpeedData.Length = 0;

  /**舵机与图像的滤波限幅  抖动大就把下面四个往小调  反应迟钝就往大调**/
  SystemData.steer_dead = 0.6;         //偏差死区(像素)  直道抖就加到1.0
  SystemData.steer_d_lpf = 0.35;       //D项低通系数  抖就减小  甩尾就加大
  SystemData.steer_slew = 60;          //舵机单周期(10ms)最大变化量  抖就减小到40
  SystemData.det_lpf = 0.45;           //图像偏差低通系数
  SystemData.det_slew = 6.0;           //图像偏差单帧最大变化量(像素)

  /**位置式pid参数**/
  SteerPIDdata.P = 11.8;
  SteerPIDdata.I = 0.0;
  //D从30改成15
  //原来微分是"一次整帧差值、一次0"的交替脉冲  平均下来只有半个D在起作用  另外半个全变成了抖动
  //现在微分每个周期都连续输出  同样的D等于阻尼翻倍  所以要减半才和原来的阻尼量级相当
  SteerPIDdata.D = 15.0;

}
