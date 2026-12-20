/*
 * tft180.c
 *
 *  Created on: 2024年3月4日
 *      Author: xiaoming
 */

#include "C_H.h"
#include "tft180.h"
#include "zf_common_headfile.h"
#include "motor.h"

extern int sanchachazhi;
extern int16 speed1;
extern int16 speed2;
extern uint16 adcleft;
extern uint16 adcmiddle;
extern uint16 adcright;
extern int16 Speed_Goal_l;
extern int16 Speed_Goal_r;
extern int ycircle;
extern int xcircle;
extern int axcircle;
extern int aycircle;
extern int bxcircle;
extern int bycircle;
extern float ang_l;
extern int outacc_flag;
extern int Speed_Goal;
int jishu=0;
extern int run_flag;
extern int ceshi_flag;
extern float variance_acc;
void tft180()
{  //  tft180_displayimage032_zoom(Image_Use[0], LCDW, LCDH, LCDW, LCDH);    //灰度图像
   // tft180_displayimage03x(mt9v03x_image[0], 94, 60);
    static uint8 refresh_cnt = 0;

    //跑车的时候刷屏很慢  主循环里刷一次要几十毫秒  图像处理周期被直接拖长
    //控制周期一长一短  舵机就跟着一顿一顿  所以跑起来之后降频显示
    if(run_flag != 0)
    {
        refresh_cnt++;
        if(refresh_cnt < 20)
            return;
        refresh_cnt = 0;
    }

    if(run_flag == 0)
              {
    tft180_show_gray_image(0,0,Pixle[0],LCDW,LCDH,LCDW,LCDH,1);             //二值化图像

   //  tft180_displayimage032_zoom(mt9v03x_image_dvp[0], 188, 120, 160, 120);    //灰度图像
    drawleftline();     //画左边线
    drawrightline();    //画右边线
////    drawcenterline();   //画中线
//    //draw_math();
    drawoffline();      //画图像顶边
    drawtowpointUP();   //画前瞻范围上线
    drawtowpointDOWN(); //画前瞻范围下线
              }
    tft180_show_string(0,60,"cha");
    tft180_show_int(30,60,ImageStatus.Det_True-39,3);
    tft180_show_string(0,75,"8l");
    tft180_show_int(30,75,speed1,3);         ///八领域左丢线
    tft180_show_string(0,90,"8r");
    tft180_show_int(30,90,ImageStatus.Road_type,3);        //八领域右丢线
    tft180_show_string(0,105,"ptl");
    tft180_show_int(30,105,ImageStatus.Left_Line,3);         //边缘追逐左丢线
    tft180_show_string(0,120,"ptr");
    tft180_show_int(30,120,ImageStatus.Right_Line,3);         //边缘追逐右丢线
    tft180_show_string(0,135,"cir");
    tft180_show_int(30,135,ImageFlag.image_element_rings_flag,1);
    tft180_show_string(90,75,"fc");
    tft180_show_int(80,75, ImageStatus.Road_type,3);         ///八领域左丢线
//    tft180_show_string(0,60,"l");
//    tft180_show_uint(30,60,adcleft,4);
////    tft180_show_string(60,75,"adm");
////    tft180_show_uint(90,75,adcmsun,4);
//    tft180_show_string(0,75,"r");
//    tft180_show_uint(30,75,adcright,4);
//    tft180_show_string(0,90,"sum");
//    tft180_show_uint(30,90,adcsum,4);

//    tft180_show_string(60,120,"sz");
//    tft180_show_uint(90,120,ImageStatus.Cross_ture_lenth*OX,3);
//    tft180_show_string(60,105,"p3x");
//    tft180_show_int(90,105,ImageStatus.pansancha_Lenth*OX,3);
    //tft180_show_string(60,120,"cr1");
    //tft180_show_uint(90,120,ImageStatus.Cirque1lenth*OX,4);



}

void drawleftline()
{
    int x;
     for(int i=0;i<=59;i+=1)
     {
        x=ImageDeal[i].LeftBorder;
        tft180_draw_point(x,i,RGB565_RED);
     }
}

void drawrightline()
{
    int x;
      for(int i=0;i<=59;i+=1)
      {
          x=ImageDeal[i].RightBorder;
          tft180_draw_point(x,i,RGB565_RED);
      }
}

void drawcenterline()
{
    int x;
     for(int i=0;i<=58;i+=1)
     {
//        x=ImageDeal[i].Center;
       // x = (ImageDeal[i].RightBorder + ImageDeal[i].LeftBorder)/2;
         x = (ImageDeal[i].RightBorder - ImageDeal[i].LeftBorder)/2;
        //tft180_draw_point(x,i,RGB565_BLUE);
         if(jishu<=58)
         {
          wireless_uart_send_byte(x);
          jishu++;
         }

     }
}

void draw_math()
{
    int x;
    int j=0;
    int y =0;
    for(int i =4;i<=58;i++)
    {
            x = (ImageDeal[i].RightBorder - ImageDeal[i].LeftBorder)/2;
            tft180_show_int(j,y,x,2);
            j+=15;

            if(j>100){j = 0;y+=15;}
    }
}
void drawoffline()
{
    int x;
     for(int i=0;i<=79;i+=1)
     {
         x=ImageStatus.OFFLine;
         tft180_draw_point(i,x,RGB565_RED);
     }
}

void drawtowpointUP()
{
    int x;
      for(int i=0;i<=79;i+=1)
      {
          x=ImageStatus.TowPoint-5;
          tft180_draw_point(i,x,RGB565_CYAN);
      }
}

void drawtowpointDOWN()
{
    int x;
      for(int i=0;i<=79;i+=1)
      {
          x=ImageStatus.TowPoint+5;
          tft180_draw_point(i,x,RGB565_CYAN);
      }
}


