/*******************************************
Final Lab
Submitted by: Matty Rotman and Hagai Josef

*******************************************/
#ifndef _app_H_
#define _app_H_

//------------------------------------------------------------------------------  
//           Global enumerate variables
enum FSMstate{state0,state1,state2,state3,state4,state5,state6,state7,state8,state9};
enum FSM_script{
	script_sleep,
	script_idle,
	script_receive_script,
	script_receive_text,
	script_view_file,
	script_calibrate,
	script_execute
};
enum FSM_telemeter{tele_sleep, tele_action};
enum FSM_object_detector{detector_sleep, detector_action};
enum FSM_light_detector{light_sleep, light_calibrate, light_scan};
enum FSM_light_object_detector{light_object_sleep, light_object_scan};
enum SYSmode{mode0,mode1,mode2,mode3,mode4}; 
//------------------------------------------------------------------------------

#endif



