#include "../Inc/helper_3dmath.h"

// QUATERNION
// ------------------------------------------------------------------------------------

void Quaternion_init(Quaternion *q) {
	q->w = 1.0f;
	q->x = 0.0f;
	q->y = 0.0f;
	q->z = 0.0f;
}

void Quaternion_InitInitValued(Quaternion *q, float nw, float nx, float ny, float nz) {
	q->w = nw;
	q->x = nx;
	q->y = ny;
	q->z = nz;
}

void Quaternion_getProduct(Quaternion *q1, Quaternion *q2, Quaternion *qp) {
	// Quaternion multiplication is defined by:
	//     (Q1 * Q2).w = (w1w2 - x1x2 - y1y2 - z1z2)
	//     (Q1 * Q2).x = (w1x2 + x1w2 + y1z2 - z1y2)
	//     (Q1 * Q2).y = (w1y2 - x1z2 + y1w2 + z1x2)
	//     (Q1 * Q2).z = (w1z2 + x1y2 - y1x2 + z1w2

	// Store in temporary var
	Quaternion tp;

	tp.w = q1->w * q2->w - q1->x * q2->x - q1->y * q2->y - q1->z * q2->z; // new w
	tp.x = q1->w * q2->x + q1->x * q2->w + q1->y * q2->z - q1->z * q2->y; // new x
	tp.y = q1->w * q2->y - q1->x * q2->z + q1->y * q2->w + q1->z * q2->x; // new y
	tp.z = q1->w * q2->z + q1->x * q2->y - q1->y * q2->x + q1->z * q2->w; // new z

	qp->w = tp.w;
	qp->x = tp.x;
	qp->y = tp.y;
	qp->z = tp.z;
}

void Quaternion_getConjugate(Quaternion *q, Quaternion *qp) {
	qp->w = q->w;
	qp->x = -q->x;
	qp->y = -q->y;
	qp->z = -q->z;
}

float Quaternion_getMagnitude(Quaternion *q) {
	return sqrt(q->w * q->w + q->x * q->x + q->y * q->y + q->z * q->z);
}

void Quaternion_getNormalized(Quaternion *q, Quaternion *qp) {
	qp->w = q->w;
	qp->x = q->x;
	qp->y = q->y;
	qp->z = q->z;
	Quaternion_normalize(qp);
}

void Quaternion_normalize(Quaternion *q) {
	float m = Quaternion_getMagnitude(q);
	q->w /= m;
	q->x /= m;
	q->y /= m;
	q->z /= m;
}

// VECTORINT16
// ------------------------------------------------------------------------------------

void VectorInt16_Init(VectorInt16 *v) {
	v->x = 0;
	v->y = 0;
	v->z = 0;
}

void VectorInt16_InitValued(VectorInt16 *v, int16_t nx, int16_t ny, int16_t nz) {
	v->x = nx;
	v->y = ny;
	v->z = nz;
}

float VectorInt16_getMagnitude(VectorInt16 *v) {
	return sqrt(v->x * v->x + v->y * v->y + v->z * v->z);
}

void VectorInt16_getNormalized(VectorInt16 *v, VectorInt16 *vp) {
	vp->x = v->x;
	vp->y = v->y;
	vp->z = v->z;
	VectorInt16_normalize(vp);
}

void VectorInt16_getRotated(VectorInt16 *v, Quaternion *q, VectorInt16 *vp) {
	vp->x = v->x;
	vp->y = v->y;
	vp->z = v->z;
	VectorInt16_rotate(vp, q);
}

void VectorInt16_normalize(VectorInt16 *v) {
	float m = VectorInt16_getMagnitude(v);
	v->x /= m;
	v->y /= m;
	v->z /= m;
}

void VectorInt16_rotate(VectorInt16 *v, Quaternion *q) {
	// http://www.cprogramming.com/tutorial/3d/quaternions.html
	// http://www.euclideanspace.com/maths/algebra/realNormedAlgebra/quaternions/transforms/index.htm
	// http://content.gpwiki.org/index.php/OpenGL:Tutorials:Using_Quaternions_to_represent_rotation
	// ^ or: http://webcache.googleusercontent.com/search?q=cache:xgJAp3bDNhQJ:content.gpwiki.org/index.php/OpenGL:Tutorials:Using_Quaternions_to_represent_rotation&hl=en&gl=us&strip=1

	// P_out = q * P_in * conj(q)
	// - P_out is the output vector
	// - q is the orientation quaternion
	// - P_in is the input vector (a*aReal)
	// - conj(q) is the conjugate of the orientation quaternion (q=[w,x,y,z], q*=[w,-x,-y,-z])
	Quaternion *p = {0};
	Quaternion_InitInitValued(p, 0, v->x, v->y, v->z);

	// quaternion multiplication: q * p, stored back in p
	Quaternion_getProduct(q, p, p);

	// quaternion multiplication: p * conj(q), stored back in p
	Quaternion *conj = {0};
	Quaternion_getConjugate(q, conj);
	Quaternion_getProduct(p, conj, p);

	// p quaternion is now [0, x', y', z']
	v->x = p->x;
	v->y = p->y;
	v->z = p->z;
}

// VECTORFLOAT
// ------------------------------------------------------------------------------------

void VectorFloat_Init(VectorFloat *v) {
	v->x = 0;
	v->y = 0;
	v->z = 0;
}

void VectorFloat_InitInitValued(VectorFloat *v, float nx, float ny, float nz) {
	v->x = nx;
	v->y = ny;
	v->z = nz;
}

float VectorFloat_getMagnitude(VectorFloat *v) {
	return sqrt(v->x * v->x + v->y * v->y + v->z * v->z);
}

void VectorFloat_getNormalized(VectorFloat *v, VectorFloat *vp) {
	vp->x = v->x;
	vp->y = v->y;
	vp->z = v->z;
	VectorFloat_normalize(vp);
}

void VectorFloat_getRotated(VectorFloat *v, Quaternion *q, VectorFloat *vp) {
	vp->x = v->x;
	vp->y = v->y;
	vp->z = v->z;
	VectorFloat_rotate(vp, q);
}

void VectorFloat_normalize(VectorFloat *v) {
	float m = VectorFloat_getMagnitude(v);
	v->x /= m;
	v->y /= m;
	v->z /= m;
}

void VectorFloat_rotate(VectorFloat *v, Quaternion *q) {
	// http://www.cprogramming.com/tutorial/3d/quaternions.html
	// http://www.euclideanspace.com/maths/algebra/realNormedAlgebra/quaternions/transforms/index.htm
	// http://content.gpwiki.org/index.php/OpenGL:Tutorials:Using_Quaternions_to_represent_rotation
	// ^ or: http://webcache.googleusercontent.com/search?q=cache:xgJAp3bDNhQJ:content.gpwiki.org/index.php/OpenGL:Tutorials:Using_Quaternions_to_represent_rotation&hl=en&gl=us&strip=1

	// P_out = q * P_in * conj(q)
	// - P_out is the output vector
	// - q is the orientation quaternion
	// - P_in is the input vector (a*aReal)
	// - conj(q) is the conjugate of the orientation quaternion (q=[w,x,y,z], q*=[w,-x,-y,-z])
	Quaternion *p = {0};
	Quaternion_InitValued(p, 0, v->x, v->y, v->z);

	// quaternion multiplication: q * p, stored back in p
	Quaternion_getProduct(q, p, p);

	// quaternion multiplication: p * conj(q), stored back in p
	Quaternion *conj = {0};
	Quaternion_getConjugate(q, conj);
	Quaternion_getProduct(p, conj, p);

	// p quaternion is now [0, x', y', z']
	v->x = p->x;
	v->y = p->y;
	v->z = p->z;
}
