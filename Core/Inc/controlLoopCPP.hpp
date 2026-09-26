/*
 * controlLoopCPP.hpp
 *
 *  Created on: Dec 7, 2025
 *      Author: willi
 */

#ifndef INC_CONTROLLOOPCPP_HPP_
#define INC_CONTROLLOOPCPP_HPP_

void controlLoopCPP();
void setServoAngle();


#ifdef __cplusplus

extern "C"
{
#endif
	void controlLoopC();
#ifdef __cplusplus
}
#endif




#endif /* INC_CONTROLLOOPCPP_HPP_ */
