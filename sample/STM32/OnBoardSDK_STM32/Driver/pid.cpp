#include "pid.h"
#include "main.h"


fp32 Position_Type_PID(Pid_error *sptr, Pid_parameter *PID, fp32 NowData, fp32 Point)
{
		fp32 error , final_output; 
		
		error = Point - NowData;    
		
	  LimitMax(error , PID->err_limit);

		sptr->SumError += PID->i * error;
		
	  LimitMax(sptr->SumError , PID->i_limit);
	  	
		final_output = PID->p * error + sptr->SumError + PID->d * (error  - sptr->LastError);
		
		sptr->LastError = error;  
		
	  if (PID->output_limit != 0)	    
		    LimitMax(final_output , PID->output_limit);	  
	
		return final_output;      	
}

/**
 * @brief 基于时间常数的低通滤波器
 * @param input 当前输入值
 * @param output 上一次输出值（需要保持状态）
 * @param dt 采样时间间隔（秒）
 * @param tau 时间常数（秒），值越大滤波效果越强
 * @return 滤波后的输出值
 */
float lowPassFilterWithTau(float input, float& output, float dt, float tau)
{
    float alpha = dt / (tau + dt);
    output = alpha * input + (1.0f - alpha) * output;
    return output;
}



