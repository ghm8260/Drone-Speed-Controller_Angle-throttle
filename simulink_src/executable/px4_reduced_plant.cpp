#define S_FUNCTION_NAME px4_reduced_plant
#define S_FUNCTION_LEVEL 2
#include "simstruc.h"
#include "reduced_plant.hpp"
static void mdlInitializeSizes(SimStruct* S){
 ssSetNumSFcnParams(S,2);if(ssGetNumSFcnParams(S)!=ssGetSFcnParamsCount(S))return;
 if(!mxIsDouble(ssGetSFcnParam(S,0))||mxIsComplex(ssGetSFcnParam(S,0))||mxGetNumberOfElements(ssGetSFcnParam(S,0))!=CONFIG_COUNT||!mxIsDouble(ssGetSFcnParam(S,1))||mxIsComplex(ssGetSFcnParam(S,1))||mxGetNumberOfElements(ssGetSFcnParam(S,1))!=3){ssSetErrorStatus(S,"Wrong plant/config parameter type or size.");return;}
 ssSetSFcnParamTunable(S,0,0);ssSetSFcnParamTunable(S,1,0);
 ssSetNumContStates(S,0);ssSetNumDiscStates(S,1);
 if(!ssSetNumInputPorts(S,2))return;
 ssSetInputPortWidth(S,0,OUTPUT_COUNT);ssSetInputPortDirectFeedThrough(S,0,0);ssSetInputPortRequiredContiguous(S,0,1);
 ssSetInputPortWidth(S,1,1);ssSetInputPortDirectFeedThrough(S,1,0);ssSetInputPortRequiredContiguous(S,1,1);
 if(!ssSetNumOutputPorts(S,1))return;ssSetOutputPortWidth(S,0,22);ssSetNumSampleTimes(S,1);ssSetNumPWork(S,1);
 ssSetOperatingPointCompliance(S,DISALLOW_OPERATING_POINT);
}
static void mdlInitializeSampleTimes(SimStruct* S){SimProfile p{mxGetPr(ssGetSFcnParam(S,0))};ssSetSampleTime(S,0,p.number("control_period_s",.01));ssSetOffsetTime(S,0,0);}
#define MDL_START
static void mdlStart(SimStruct* S){try{SimProfile p{mxGetPr(ssGetSFcnParam(S,0))};const double* x=mxGetPr(ssGetSFcnParam(S,1));if(!std::isfinite(x[0])||!std::isfinite(x[1])||!std::isfinite(x[2])||x[2]<=0){ssSetErrorStatus(S,"Plant parameters must be [height yaw attitude_tau>0].");return;}ssSetPWorkValue(S,0,new ReducedPlant(p,x[0],x[1],x[2]));}catch(...){ssSetErrorStatus(S,"Plant initialization failed.");}}
static void mdlOutputs(SimStruct* S,int_T){auto* w=static_cast<ReducedPlant*>(ssGetPWorkValue(S,0));if(!w)return;auto s=w->s;s.time_s=s.sample_time_s=ssGetT(S);encodeState(s,ssGetOutputPortRealSignal(S,0));}
#define MDL_UPDATE
static void mdlUpdate(SimStruct* S,int_T){auto* w=static_cast<ReducedPlant*>(ssGetPWorkValue(S,0));if(w)w->advance(static_cast<const double*>(ssGetInputPortSignal(S,0)),*static_cast<const double*>(ssGetInputPortSignal(S,1)));ssGetRealDiscStates(S)[0]+=1;}
static void mdlTerminate(SimStruct* S){delete static_cast<ReducedPlant*>(ssGetPWorkValue(S,0));ssSetPWorkValue(S,0,nullptr);}
#ifdef MATLAB_MEX_FILE
#include "simulink.c"
#endif
