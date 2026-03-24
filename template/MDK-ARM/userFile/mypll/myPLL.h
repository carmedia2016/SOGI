#ifndef __myPPL_H
#define __myPPL_H


#include "arm_math.h"

//#include "main.h"
typedef struct
{
	float x, y;
	float a1, a2;
	float b0, b2;
	float qb0, qb1, qb2;
	float ui0, ui1, ui2;
	float ua0, ua1, ua2;
	float ub0, ub1, ub2;
} SOGI_TypeDef;

typedef struct
{
	float x0, x1,x2;
	float y0, y1,y2;

} PR_TypeDef;
typedef struct
{
	float error_wt;
	float ActivePower;
	float ReactivePower;
	float n,m; //下垂控制系数
	float Vref,PQ_wt,PQ_wast_wt,PQ_v; 
	float pi_out;

} Droop_TypeDef;
typedef struct
{
	float a,b,c;
	float ui0,ui1;
	float uo0,uo1;
} LP_filter_TypeDef;

float MyFmod(float _X, float _Y);


void SOGI_Parameter_Init(SOGI_TypeDef *Pamer, float k, float Ts, float w);//SOGI变换初始化
void SOGI_transfrom(SOGI_TypeDef *Pamer, float in);//SOGI变换
void park_f32(SOGI_TypeDef *Pamer,float sinVal,float cosVal);//park变换函数

void Low_pass_filter_init(LP_filter_TypeDef *Pamer,float A,float B,float C);  //低通滤波器
void Low_pass_filter(LP_filter_TypeDef *Pamer ,float in);  //低通滤波器

float f32_PR_Calculate(PR_TypeDef *PR_Pamer ,float error );
void PR_init(PR_TypeDef *PR_Pamer);
	

#endif

