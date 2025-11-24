#pragma once

#include <cmath>
#include <Eigen/Dense>

namespace math
{

constexpr float CONSTANTS_ONE_G = 9.80665f;   
   
template<typename _Tp>
constexpr _Tp constrain(_Tp val, _Tp min_val, _Tp max_val)
{
	return (val < min_val) ? min_val : ((val > max_val) ? max_val : val);
}

inline double deg_to_rad(const double d)
{
   return d / 180.0 * M_PI;
}

inline double rad_to_deg(const double r)
{
   return r / M_PI * 180.0;
}

inline bool is_finite(float x) 
{
   return __builtin_isfinite(x);
}

inline bool is_finite(double x) 
{
   return __builtin_isfinite(x);
}

inline bool is_all_finite(const Eigen::Vector3f &v)
{
   return is_finite(v.x()) && is_finite(v.y()) && is_finite(v.z());
}

template<typename _Tp>
void add_nn(_Tp &setpoint, const _Tp addition)
{
   if (is_finite(setpoint) && is_finite(addition)) {
      setpoint += addition;
   } else if (!is_finite(setpoint)) {
      setpoint = addition;
   }
}

inline void add_nn_v(Eigen::Vector3f &setpoint, const Eigen::Vector3f &addition)
{
	for (int i = 0; i < 3; i++) {
		add_nn(setpoint[i], addition[i]);
	}
}

inline void set_nan_zero_v(Eigen::Vector3f &vector)
{
	add_nn_v(vector, {0.f, 0.f, 0.f});
}

}