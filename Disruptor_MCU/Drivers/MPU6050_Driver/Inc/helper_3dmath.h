// I2C device class (I2Cdev) demonstration Arduino sketch for MPU6050 class, 3D math helper
// 6/5/2012 by Jeff Rowberg <jeff@rowberg.net>
// Updates should (hopefully) always be available at https://github.com/jrowberg/i2cdevlib
//
// Changelog:
//     2012-06-05 - add 3D math helper file to DMP6 example sketch

/* ============================================
 I2Cdev device library code is placed under the MIT license
 Copyright (c) 2012 Jeff Rowberg

 Permission is hereby granted, free of charge, to any person obtaining a copy
 of this software and associated documentation files (the "Software"), to deal
 in the Software without restriction, including without limitation the rights
 to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 copies of the Software, and to permit persons to whom the Software is
 furnished to do so, subject to the following conditions:

 The above copyright notice and this permission notice shall be included in
 all copies or substantial portions of the Software.

 THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 THE SOFTWARE.
 ===============================================
 */

#ifndef _HELPER_3DMATH_H_
#define _HELPER_3DMATH_H_

#include "math.h"
#include "stdint.h"

// QUATERNION
// ------------------------------------------------------------------------------------

typedef struct {
	float w;
	float x;
	float y;
	float z;
} Quaternion;

// Constructors
void Quaternion_Init(Quaternion *q);
void Quaternion_InitValued(Quaternion *q, float nw, float mx, float ny, float nz);
// Non-modifying functions
void Quaternion_getProduct(Quaternion *q1, Quaternion *q2, Quaternion *qp);
void Quaternion_getConjugate(Quaternion *q, Quaternion *qp);
float Quaternion_getMagnitude(Quaternion *q);
void Quaternion_getNormalized(Quaternion *q, Quaternion *qp);
// Modifying functions
void Quaternion_normalize(Quaternion *q);

// VECTORINT16
// ------------------------------------------------------------------------------------

typedef struct {
	int16_t x;
	int16_t y;
	int16_t z;
} VectorInt16;


// Constructors
void VectorInt16_Init(VectorInt16 *v);
void VectorInt16_InitValued(VectorInt16 *v, int16_t nx, int16_t ny, int16_t nz);
// Non-modifying functions
float VectorInt16_getMagnitude(VectorInt16 *v);
void VectorInt16_getNormalized(VectorInt16 *v, VectorInt16 *vp);
void VectorInt16_getRotated(VectorInt16 *v, Quaternion *q, VectorInt16 *vp);
// Modifying functions
void VectorInt16_normalize(VectorInt16 *v);
void VectorInt16_rotate(VectorInt16 *v, Quaternion *q);

// VECTORFLOAT
// ------------------------------------------------------------------------------------

typedef struct {
	float x;
	float y;
	float z;
} VectorFloat;

// Constructors
void VectorFloat_Init(VectorFloat *v);
void VectorFloat_InitValued(VectorFloat *v, float nx, float ny, float nz);
// Non-modifying functions
float VectorFloat_getMagnitude(VectorFloat *v);
void VectorFloat_getNormalized(VectorFloat *v, VectorFloat *vp);
void VectorFloat_getRotated(VectorFloat *v, Quaternion *q, VectorFloat *vp);
// Modifying functions
void VectorFloat_normalize(VectorFloat *v);
void VectorFloat_rotate(VectorFloat *v, Quaternion *q);

#endif /* _HELPER_3DMATH_H_ */
