#define S_FUNCTION_NAME px4_current_core
#define S_FUNCTION_LEVEL 2
#include "simstruc.h"
#include "core_runtime.hpp"
struct Work {CoreRuntime committed,pending;Work(const FlightConfig& c):committed(c),pending(c){}};
static void mdlInitializeSizes(SimStruct* S) {
 ssSetNumSFcnParams(S,1);if(ssGetNumSFcnParams(S)!=ssGetSFcnParamsCount(S))return;
 if(!mxIsDouble(ssGetSFcnParam(S,0))||mxIsComplex(ssGetSFcnParam(S,0))||mxGetNumberOfElements(ssGetSFcnParam(S,0))!=CONFIG_COUNT){ssSetErrorStatus(S,"Rebuild runtime profile: wrong parameter count.");return;}
 ssSetSFcnParamTunable(S,0,0);
 ssSetNumContStates(S,0);ssSetNumDiscStates(S,1);
 if(!ssSetNumInputPorts(S,3))return;
 const int n[3]={22,5,4};for(int i=0;i<3;++i){ssSetInputPortWidth(S,i,n[i]);ssSetInputPortDirectFeedThrough(S,i,1);ssSetInputPortRequiredContiguous(S,i,1);}
 if(!ssSetNumOutputPorts(S,2))return;ssSetOutputPortWidth(S,0,OUTPUT_COUNT);ssSetOutputPortWidth(S,1,1);
 ssSetNumSampleTimes(S,1);ssSetNumPWork(S,1);
 ssSetOperatingPointCompliance(S,DISALLOW_OPERATING_POINT);

}
static void mdlInitializeSampleTimes(SimStruct* S) {SimProfile p{mxGetPr(ssGetSFcnParam(S,0))};ssSetSampleTime(S,0,p.number("control_period_s",.01));ssSetOffsetTime(S,0,0);}
#define MDL_START
static void mdlStart(SimStruct* S) {try{SimProfile p{mxGetPr(ssGetSFcnParam(S,0))};ssSetPWorkValue(S,0,new Work(p.config()));}catch(...){ssSetErrorStatus(S,"Cannot initialize current C++ controller.");}}
static void mdlOutputs(SimStruct* S,int_T) {
 auto* w=static_cast<Work*>(ssGetPWorkValue(S,0));if(!w)return;
 try {
  w->pending=w->committed;
  const auto s=decodeState(static_cast<const double*>(ssGetInputPortSignal(S,0)));
  const auto r=decodeRequest(static_cast<const double*>(ssGetInputPortSignal(S,1)));
  const auto* e=static_cast<const double*>(ssGetInputPortSignal(S,2));
  SimProfile p{mxGetPr(ssGetSFcnParam(S,0))};
  auto o=w->pending.evaluate(s,r,e,p);pack(o,ssGetOutputPortRealSignal(S,0));
  ssGetOutputPortRealSignal(S,1)[0]=w->pending.supervisor;
 }catch(...){ssSetErrorStatus(S,"Exception in current C++ controller.");}
}
#define MDL_UPDATE
static void mdlUpdate(SimStruct* S,int_T) {auto* w=static_cast<Work*>(ssGetPWorkValue(S,0));if(w)w->committed=w->pending;ssGetRealDiscStates(S)[0]+=1;}
static void mdlTerminate(SimStruct* S) {delete static_cast<Work*>(ssGetPWorkValue(S,0));ssSetPWorkValue(S,0,nullptr);}
#ifdef MATLAB_MEX_FILE
#include "simulink.c"
#else
#error This S-function is for normal desktop simulation; no flight code generation.
#endif
