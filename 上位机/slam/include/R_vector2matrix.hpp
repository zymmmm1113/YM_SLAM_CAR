#ifndef __ROTATION_VECTOR_MATRIX__
#define __ROTATION_VECTOR_MATRIX__
#include "common.hpp"
#include <cmath>
namespace YM_SLAM{
    class Rotation{
        public:
        static void get_quarter_vector(float rx,float ry,float rz,Vec3f u,Vec4f& quarter);
        static void Quarter2Matrix(Vec4f quarter,Mat33f& R);
        static void get_Rotation_Matrix(float rx,float ry,float rz,Mat33f& R);
        static void Vector2Matrix(Vec3 Rvector,Mat33& R);
        static double Angle(const Mat33& R1,const Mat33& R2);
        static Vec3 Matrix2Vector(Mat33& R);
        
        private:
        
    };
}

#endif