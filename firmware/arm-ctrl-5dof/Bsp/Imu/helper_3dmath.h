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

/** 四元数类，用于3D旋转表示和姿态解算
 *  四元数是复数的扩展，由一个实部(w)和三个虚部(x,y,z)组成，
 *  可以避免欧拉角的万向节锁问题，广泛用于飞行器姿态表示。
 */
class Quaternion {
    public:
        float w;  ///< 四元数实部（标量分量）
        float x;  ///< 四元数虚部X分量
        float y;  ///< 四元数虚部Y分量
        float z;  ///< 四元数虚部Z分量
        
        /** 默认构造函数，初始化为单位四元数（表示无旋转） */
        Quaternion() {
            w = 1.0f;
            x = 0.0f;
            y = 0.0f;
            z = 0.0f;
        }
        
        /** 带参构造函数，指定四元数各分量
         *  @param nw 实部
         *  @param nx X分量
         *  @param ny Y分量
         *  @param nz Z分量
         */
        Quaternion(float nw, float nx, float ny, float nz) {
            w = nw;
            x = nx;
            y = ny;
            z = nz;
        }

        /** 四元数乘法（Hamilton积），用于组合旋转
         *  @param q 被乘四元数
         *  @return 乘积四元数 Q1 * Q2
         */
        Quaternion getProduct(Quaternion q) {
            // Quaternion multiplication is defined by:
            //     (Q1 * Q2).w = (w1w2 - x1x2 - y1y2 - z1z2)
            //     (Q1 * Q2).x = (w1x2 + x1w2 + y1z2 - z1y2)
            //     (Q1 * Q2).y = (w1y2 - x1z2 + y1w2 + z1x2)
            //     (Q1 * Q2).z = (w1z2 + x1y2 - y1x2 + z1w2
            return Quaternion(
                w*q.w - x*q.x - y*q.y - z*q.z,  // new w
                w*q.x + x*q.w + y*q.z - z*q.y,  // new x
                w*q.y - x*q.z + y*q.w + z*q.x,  // new y
                w*q.z + x*q.y - y*q.x + z*q.w); // new z
        }

        /** 获取四元数的共轭，共轭四元数表示逆旋转
         *  @return 共轭四元数 (w, -x, -y, -z)
         */
        Quaternion getConjugate() {
            return Quaternion(w, -x, -y, -z);
        }
        
        /** 获取四元数的模长
         *  @return 模长 sqrt(w^2 + x^2 + y^2 + z^2)
         */
        float getMagnitude() {
            return sqrt(w*w + x*x + y*y + z*z);
        }
        
        /** 归一化当前四元数，使其模长为1 */
        void normalize() {
            float m = getMagnitude();
            w /= m;
            x /= m;
            y /= m;
            z /= m;
        }
        
        /** 获取归一化后的四元数副本
         *  @return 归一化后的新四元数
         */
        Quaternion getNormalized() {
            Quaternion r(w, x, y, z);
            r.normalize();
            return r;
        }
};

/** 16位整数三维向量类，用于存储传感器原始数据
 *  支持向量旋转、归一化等基本3D操作
 */
class VectorInt16 {
    public:
        int16_t x;  ///< X轴分量
        int16_t y;  ///< Y轴分量
        int16_t z;  ///< Z轴分量

        /** 默认构造函数，初始化为零向量 */
        VectorInt16() {
            x = 0;
            y = 0;
            z = 0;
        }
        
        /** 带参构造函数
         *  @param nx X分量
         *  @param ny Y分量
         *  @param nz Z分量
         */
        VectorInt16(int16_t nx, int16_t ny, int16_t nz) {
            x = nx;
            y = ny;
            z = nz;
        }

        /** 获取向量模长
         *  @return 模长 sqrt(x^2 + y^2 + z^2)
         */
        float getMagnitude() {
            return sqrt(x*x + y*y + z*z);
        }

        /** 归一化当前向量 */
        void normalize() {
            float m = getMagnitude();
            x /= m;
            y /= m;
            z /= m;
        }
        
        /** 获取归一化后的向量副本
         *  @return 归一化后的新向量
         */
        VectorInt16 getNormalized() {
            VectorInt16 r(x, y, z);
            r.normalize();
            return r;
        }
        
        /** 使用四元数旋转当前向量
         *  公式: P_out = q * P_in * conj(q)
         *  @param q 旋转四元数指针
         */
        void rotate(Quaternion *q) {
            // http://www.cprogramming.com/tutorial/3d/quaternions.html
            // http://www.euclideanspace.com/maths/algebra/realNormedAlgebra/quaternions/transforms/index.htm
            // http://content.gpwiki.org/index.php/OpenGL:Tutorials:Using_Quaternions_to_represent_rotation
            // ^ or: http://webcache.googleusercontent.com/search?q=cache:xgJAp3bDNhQJ:content.gpwiki.org/index.php/OpenGL:Tutorials:Using_Quaternions_to_represent_rotation&hl=en&gl=us&strip=1
        
            // P_out = q * P_in * conj(q)
            // - P_out is the output vector
            // - q is the orientation quaternion
            // - P_in is the input vector (a*aReal)
            // - conj(q) is the conjugate of the orientation quaternion (q=[w,x,y,z], q*=[w,-x,-y,-z])
            Quaternion p(0, x, y, z);

            // quaternion multiplication: q * p, stored back in p
            p = q -> getProduct(p);

            // quaternion multiplication: p * conj(q), stored back in p
            p = p.getProduct(q -> getConjugate());

            // p quaternion is now [0, x', y', z']
            x = p.x;
            y = p.y;
            z = p.z;
        }

        /** 获取旋转后的向量副本
         *  @param q 旋转四元数指针
         *  @return 旋转后的新向量
         */
        VectorInt16 getRotated(Quaternion *q) {
            VectorInt16 r(x, y, z);
            r.rotate(q);
            return r;
        }
};

/** 浮点三维向量类，用于存储高精度向量数据
 *  支持向量旋转、归一化等基本3D操作
 */
class VectorFloat {
    public:
        float x;  ///< X轴分量
        float y;  ///< Y轴分量
        float z;  ///< Z轴分量

        /** 默认构造函数，初始化为零向量 */
        VectorFloat() {
            x = 0;
            y = 0;
            z = 0;
        }
        
        /** 带参构造函数
         *  @param nx X分量
         *  @param ny Y分量
         *  @param nz Z分量
         */
        VectorFloat(float nx, float ny, float nz) {
            x = nx;
            y = ny;
            z = nz;
        }

        /** 获取向量模长
         *  @return 模长 sqrt(x^2 + y^2 + z^2)
         */
        float getMagnitude() {
            return sqrt(x*x + y*y + z*z);
        }

        /** 归一化当前向量 */
        void normalize() {
            float m = getMagnitude();
            x /= m;
            y /= m;
            z /= m;
        }
        
        /** 获取归一化后的向量副本
         *  @return 归一化后的新向量
         */
        VectorFloat getNormalized() {
            VectorFloat r(x, y, z);
            r.normalize();
            return r;
        }
        
        /** 使用四元数旋转当前向量
         *  公式: P_out = q * P_in * conj(q)
         *  @param q 旋转四元数指针
         */
        void rotate(Quaternion *q) {
            Quaternion p(0, x, y, z);

            // quaternion multiplication: q * p, stored back in p
            p = q -> getProduct(p);

            // quaternion multiplication: p * conj(q), stored back in p
            p = p.getProduct(q -> getConjugate());

            // p quaternion is now [0, x', y', z']
            x = p.x;
            y = p.y;
            z = p.z;
        }

        /** 获取旋转后的向量副本
         *  @param q 旋转四元数指针
         *  @return 旋转后的新向量
         */
        VectorFloat getRotated(Quaternion *q) {
            VectorFloat r(x, y, z);
            r.rotate(q);
            return r;
        }
};

#endif /* _HELPER_3DMATH_H_ */