#ifndef __FUNCTION_H
#define __FUNCTION_H	
#include "myPLL.h"
#include "main.h"
#include "arm_math.h"
#define CCMRAM  __attribute__((section("ccmram")))//程序copy至内存，加快运行速度
#define pi 3.1415926536f
#define pi2 6.28318f
#define ADC0_Offset  1718   	 	 //交流电流采样芯片基准电压
#define ADC1_Offset  1856    		 //3V的ADC参考电压，1.5V基准电压
#define ADC2_Offset  1839    		 //3V的ADC参考电压，1.5V基准电压
#define ADC3_Offset  0    			//直流电压采样
#define Ts  3.125e-5f    //3V的ADC参考电压，1.5V基准电压
#define OFF_grid_wt  9817.46875e-6f //离网控制角速度定义
#define ADC0_scaling_factor 5.838e-3f    //实际电流到ADC衰减值 
#define ADC1_scaling_factor	26.382e-3f  	//实际电压到ADC衰减值
#define ADC2_scaling_factor	1.098e-3f 	//实际到ADC衰减值
#define ADC3_scaling_factor	0.01256667f 	//实际到ADC衰减值
///////////////////////////////////////////////////
/*
原创设计：淘宝店铺 ： 麟桀电子
b站 林威-- 2025/6/20
请勿传播尊重版权
*/
typedef struct
{
	int32_t uo_average;
	int32_t uo_sum;
	int16_t uo_code[640];
	int32_t io_average;
	int32_t io_sum;
	int16_t io_code[640];
	
} Average_TypeDef; //平均值结构体

typedef struct   //离网控制结构体
{
	float32_t now_yo;//当前输出电压
	float32_t now_yo_goal;//当前输出电压
	float32_t now_yo_pi_out; //当前输出电压控制的pi输出
}Off_grid_Average_pi;
typedef struct   //锁相环控制结构体
{
	float pll_wt;
	float Q_out;
	float D_out;
	float pll_pi_out;
}SOGI_pll_lock_struct;
//////////////////////////////////////////////////
//////////////////////////////////////////////////

////////////////函数声明/////////////////////////
void sys_init(void); //系统初始化
void PWM_set( int32_t __PWM_Duty); //装载PWM
void SOGI_pll_lock_init();
void getAcOutAverage(Average_TypeDef *pamer,int16_t ADC_U,int16_t ADC_I,int16_t i);
void off_average_contrl_pid_init();
void off_uo_average_contrl(Off_grid_Average_pi *OFF_UI_,
				arm_pid_instance_f32 *Off_grid_pid_U,
				Average_TypeDef *pamer,
				float wt,
				int32_t *PWMDuty
);
void SOGI_pll_lock(SOGI_pll_lock_struct *__pll_lock,
					arm_pid_instance_f32 *__pll_pi,
					SOGI_TypeDef *SOGI
					);
////////////////////////////////////////////////////////
////////////////////////变量声明//////////////////////////
extern   uint16_t ADC_CODE[4];   //ADC外设到内存地址
extern int32_t PWM_Duty;
//////////////////////二阶广义积分器结构体变量/////////////////////////////
extern SOGI_TypeDef SOGI_U; 				//交流电压的二阶广义积分器结构体变量
extern SOGI_TypeDef SOGI_I; 				//交流电流的二阶广义积分器结构体变量
extern Average_TypeDef AC_U_I_average;//平均值控制结构体
extern Average_TypeDef DC_U_I_average;//平均值控制结构体
extern arm_pid_instance_f32 Off_grid_pid_U;  	//离网控制pid参数
extern Off_grid_Average_pi OFF_UI_;  //离网控制结构体变量
extern SOGI_pll_lock_struct SOGI_pll_lock_U; //电压锁相环结构体变量
extern arm_pid_instance_f32 U_pll_lock_pi; //电压锁相环pi控制变量
///////////////////////////////////////////////////////////////////////////
#endif




