// SPDX-FileCopyrightText: 2021 Daniel Laidig <laidig@control.tu-berlin.de>
// SPDX-License-Identifier: MIT
#include "pyro_algo_vqf_eskf.h"
#include "imu_base_drv.h"

#include "arm_math.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <limits>

namespace pyro
{
namespace
{
constexpr float deg_to_rad = 0.01745329251994329577f;
constexpr float gravity = 9.80665f;
constexpr float vibration_tau = 0.05f;
constexpr float min_acc_confidence = 0.2f;
constexpr float max_correction_angle = 0.1f;

using vector3_t = vqf_eskf_t::vector3_t;
using quaternion_t = vqf_eskf_t::quaternion_t;
using mat3_t = std::array<float, 9>;

inline float square(float value)
{
    return value * value;
}

inline bool is_finite(float value)
{
#ifdef PYRO_DISABLE_FINITE_CHECKS
    (void)value;
    return true;
#else
    uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    return (bits & 0x7f800000U) != 0x7f800000U;
#endif
}

template <std::size_t N>
bool is_finite(const std::array<float, N> &values)
{
    for (float value : values)
        if (!is_finite(value))
            return false;
    return true;
}

inline vector3_t vec_add(const vector3_t &a, const vector3_t &b)
{
    return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}

inline vector3_t vec_sub(const vector3_t &a, const vector3_t &b)
{
    return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}

inline vector3_t vec_scale(const vector3_t &a, float s)
{
    return {a[0] * s, a[1] * s, a[2] * s};
}

float norm(const vector3_t &value)
{
    return sqrtf(square(value[0]) + square(value[1]) + square(value[2]));
}

quaternion_t multiply(const quaternion_t &a, const quaternion_t &b)
{
    quaternion_t result;
    arm_quaternion_product_single_f32(a.data(), b.data(), result.data());
    return result;
}

quaternion_t normalized(const quaternion_t &q)
{
    quaternion_t result;
    arm_quaternion_normalize_f32(q.data(), result.data(), 1);
    return result;
}

vector3_t rotate(const quaternion_t &q, const vector3_t &v)
{
    const float w = q[0], x = q[1], y = q[2], z = q[3];
    const float tx = 2.0f * (y * v[2] - z * v[1]);
    const float ty = 2.0f * (z * v[0] - x * v[2]);
    const float tz = 2.0f * (x * v[1] - y * v[0]);
    return {v[0] + w * tx + y * tz - z * ty,
            v[1] + w * ty + z * tx - x * tz,
            v[2] + w * tz + x * ty - y * tx};
}

void mat3_mul(const mat3_t &a, const mat3_t &b, mat3_t &out)
{
    for (std::size_t r = 0; r < 3; ++r)
    {
        const float *ar = &a[r * 3];
        for (std::size_t c = 0; c < 3; ++c)
            out[r * 3 + c] = ar[0] * b[c] + ar[1] * b[3 + c] + ar[2] * b[6 + c];
    }
}

void mat3_mul_bt(const mat3_t &a, const mat3_t &b, mat3_t &out)
{
    for (std::size_t r = 0; r < 3; ++r)
    {
        const float *ar = &a[r * 3];
        for (std::size_t c = 0; c < 3; ++c)
        {
            const float *bc = &b[c * 3];
            out[r * 3 + c] = ar[0] * bc[0] + ar[1] * bc[1] + ar[2] * bc[2];
        }
    }
}

/* 角增量转旋转四元数；可选输出半角 sin/cos 给 _compute_left_jacobian 复用。 */
quaternion_t rotation_step(const vector3_t &angle,
                           float *out_sin_h = nullptr,
                           float *out_cos_h = nullptr)
{
    const float magnitude = norm(angle);
    if (magnitude < 1.0e-6f)
    {
        if (out_sin_h != nullptr) { *out_sin_h = 0.5f * magnitude; }
        if (out_cos_h != nullptr) { *out_cos_h = 1.0f; }
        return normalized({1.0f, 0.5f * angle[0], 0.5f * angle[1], 0.5f * angle[2]});
    }
    const float half = 0.5f * magnitude;
    const float sin_h = sinf(half);
    const float cos_h = cosf(half);
    if (out_sin_h != nullptr) { *out_sin_h = sin_h; }
    if (out_cos_h != nullptr) { *out_cos_h = cos_h; }
    const float scale = sin_h / magnitude;
    return {cos_h, scale * angle[0], scale * angle[1], scale * angle[2]};
}

// 将单位方向转至 +Z 的最短旋转向量，取水平两维作为倾斜新息。
vector3_t inclination_error(const vector3_t &direction)
{
    const float horizontal = sqrtf(square(direction[0]) + square(direction[1]));
    const float angle = atan2f(horizontal, direction[2]);
    if (horizontal < 1.0e-6f)
        return direction[2] < 0.0f ? vector3_t{3.14159265358979323846f, 0.0f, 0.0f}
                                   : vector3_t{direction[1], -direction[0], 0.0f};
    return {angle * direction[1] / horizontal, -angle * direction[0] / horizontal, 0.0f};
}

template <typename Sample> bool valid_stream(const sample_stream_t<Sample> &stream)
{
    return stream.available() == 0 ||
        (stream.sample != nullptr && stream.capacity >= 2U &&
         (stream.capacity & (stream.capacity - 1U)) == 0U);
}
} // namespace

status_t vqf_eskf_t::configure(const config_t &config)
{
    const float positive[] = {
        config.tau_acc, config.bias_sigma_init, config.bias_forgetting_time,
        config.bias_clip, config.bias_sigma_rest, config.rest_filter_tau,
        config.rest_th_gyr, config.rest_th_acc, config.attitude_sigma_init,
        config.gyro_noise_density, config.acc_noise, config.acc_norm_tolerance,
        config.acc_vibration_tolerance, config.acc_update_period, config.acc_nis_threshold};
    for (float value : positive)
        if (!is_finite(value) || value <= 0.0f ||
            !is_finite(square(value)) || square(value) == 0.0f)
            return PYRO_PARAM_ERROR;
    if (!is_finite(config.rest_min_t) || config.rest_min_t < 0.0f ||
        !is_finite(config.acc_recovery_t) || config.acc_recovery_t < 0.0f ||
        !is_finite(config.max_sample_gap_s) || config.max_sample_gap_s < 0.0f)
        return PYRO_PARAM_ERROR;
    const float derived[] = {
        square(config.bias_sigma_init * deg_to_rad),
        square(config.attitude_sigma_init * deg_to_rad),
        square(config.gyro_noise_density * deg_to_rad),
        square(config.bias_sigma_rest * deg_to_rad),
        square(0.1f * deg_to_rad) / config.bias_forgetting_time,
        square(config.acc_noise / gravity)};
    for (float value : derived)
        if (!is_finite(value) || value <= 0.0f)
            return PYRO_PARAM_ERROR;

    const bool first = !_initialized;
    const bool rest_changed = !first && (config.rest_bias_est_enabled != _config.rest_bias_est_enabled ||
        config.rest_filter_tau != _config.rest_filter_tau || config.rest_min_t != _config.rest_min_t ||
        config.rest_th_gyr != _config.rest_th_gyr || config.rest_th_acc != _config.rest_th_acc ||
        config.bias_clip != _config.bias_clip);
    const bool acc_changed = !first && (config.tau_acc != _config.tau_acc ||
        config.acc_noise != _config.acc_noise || config.acc_norm_tolerance != _config.acc_norm_tolerance ||
        config.acc_vibration_tolerance != _config.acc_vibration_tolerance ||
        config.acc_recovery_t != _config.acc_recovery_t ||
        config.acc_nis_threshold != _config.acc_nis_threshold);
    if (rest_changed)
    {
        _rest_gyr_lp.reset();
        _rest_acc_lp.reset();
        _state.rest_gyr_lp = {};
        _state.rest_acc_lp = {};
        _state.rest_t = 0.0f;
        _state.rest_gyr_ok = _state.rest_detected = false;
    }
    if (acc_changed)
    {
        _state.trusted_acc_t = _state.observation_t = 0.0f;
        _acc_lp.reset();
    }
    (void)_acc_lp.configure(config.tau_acc);
    (void)_rest_gyr_lp.configure(config.rest_filter_tau);
    (void)_rest_acc_lp.configure(config.rest_filter_tau);
    _config = config;
    if (first)
    {
        _initialized = true;
        return reset();
    }
    const float clip = _config.bias_clip * deg_to_rad;
    for (float &value : _state.bias)
        value = std::clamp(value, -clip, clip);
    return PYRO_OK;
}

status_t vqf_eskf_t::reset(const vector3_t &bias, float sigma)
{
    if (!_initialized)
        return PYRO_NOT_FOUND;
    if (!is_finite(bias) || !is_finite(sigma) || sigma < 0.0f ||
        !is_finite(square(sigma)))
        return PYRO_PARAM_ERROR;
    const float clip = _config.bias_clip * deg_to_rad;
    for (float value : bias)
        if (std::fabs(value) > clip)
            return PYRO_PARAM_ERROR;

    std::memset(_p, 0, sizeof(_p));
    const float att_var = square(_config.attitude_sigma_init * deg_to_rad);
    const float bias_var = sigma > 0.0f ? square(sigma) : square(_config.bias_sigma_init * deg_to_rad);
    for (std::size_t i = 0; i < 3; ++i)
    {
        _p[i][i] = att_var;
        _p[i + 3][i + 3] = bias_var;
    }
    _finish_covariance(_p);

    _state = {};
    _state.bias = bias;
    _diagnostics = {};
    _acc_lp.reset();
    _rest_gyr_lp.reset();
    _rest_acc_lp.reset();
    err_stage = 0U;
    return PYRO_OK;
}

status_t vqf_eskf_t::update(const imu_data_t &data)
{
    err_stage = 0U;
    _state.consumed_gyr = 0;
    _state.consumed_acc = 0;
    _state.updated_gyr = 0;
    _state.updated_acc = 0;
    if (!_initialized)
        return PYRO_NOT_FOUND;
    if (!valid_stream(data.gyro) || !valid_stream(data.acc))
    {
        err_stage = 1;
        return PYRO_PARAM_ERROR;
    }
    const uint16_t gyr_batch = data.gyro.available();
    const uint16_t acc_batch = data.acc.available();
    if (gyr_batch + acc_batch == 0U)
        return PYRO_WARNING;
    if (!is_finite(data.timestamp_tick_s) || data.timestamp_tick_s <= 0.0f)
    {
        err_stage = 2;
        return PYRO_PARAM_ERROR;
    }
    if ((_state.gyr_clock.initialized || _state.acc_clock.initialized) &&
        data.timestamp_tick_s != _state.timestamp_tick_s)
    {
        err_stage = 3;
        return PYRO_PARAM_ERROR;
    }

    status_t batch_result = PYRO_OK;
    uint16_t &gyr_index = _state.consumed_gyr;
    uint16_t &acc_index = _state.consumed_acc;
    while (gyr_index < gyr_batch || acc_index < acc_batch)
    {
        const bool gyro_first = gyr_index < gyr_batch &&
            (acc_index >= acc_batch ||
             uint32_t(data.acc.at(acc_index).timestamp -
                      data.gyro.at(gyr_index).timestamp) < (uint32_t{1} << 31));
        const uint32_t timestamp = gyro_first
            ? data.gyro.at(gyr_index).timestamp
            : data.acc.at(acc_index).timestamp;
        sample_clock_t &clock = gyro_first ? _state.gyr_clock : _state.acc_clock;
        const uint32_t ticks = timestamp - clock.timestamp;
        if (clock.initialized && ticks >= (uint32_t{1} << 31))
        {
            ++(gyro_first ? gyr_index : acc_index);
            err_stage = 4;
            return PYRO_PARAM_ERROR;
        }
        const float dt = clock.initialized ? static_cast<float>(ticks) * data.timestamp_tick_s : 0.0f;
        if (clock.initialized && ticks > 0 && dt <= 0.0f)
        {
            err_stage = 5;
            return PYRO_PARAM_ERROR;
        }
        if (_config.max_sample_gap_s > 0.0f && dt > _config.max_sample_gap_s)
        {
            err_stage = 6;
            return PYRO_PARAM_ERROR;
        }
        const bool duplicate = clock.initialized && ticks == 0;
        status_t result = PYRO_WARNING;
        if (gyro_first)
        {
            const auto &gyr = data.gyro.at(gyr_index).Gyro;
            if (!duplicate)
                result = _update_gyr({gyr[0], gyr[1], gyr[2]}, dt);
            if (result != PYRO_OK && result != PYRO_WARNING)
                return result;
            ++gyr_index;
        }
        else
        {
            const auto &sample = data.acc.at(acc_index).Accel;
            const vector3_t acc{sample[0], sample[1], sample[2]};
            if (!duplicate)
                result = _update_acc(acc, dt);
            ++acc_index;
        }
        if (!duplicate && (result == PYRO_OK || result == PYRO_WARNING))
        {
            (gyro_first ? _state.updated_gyr : _state.updated_acc) =
                gyro_first ? gyr_index : acc_index;
        }
        clock = {timestamp, true};
        _state.timestamp_tick_s = data.timestamp_tick_s;
        if (result == PYRO_WARNING)
            batch_result = PYRO_WARNING;
        else if (result != PYRO_OK)
            return result;
    }
    return batch_result;
}

void vqf_eskf_t::_finish_covariance(float p[6][6])
{
    for (std::size_t r = 0; r < 6; ++r)
    {
        for (std::size_t c = r + 1; c < 6; ++c)
        {
            const float avg = 0.5f * (p[r][c] + p[c][r]);
            p[r][c] = p[c][r] = avg;
        }
        const float min_var = (r < 3U) ? 1.0e-12f : 1.0e-14f;
        if (p[r][r] < min_var)
            p[r][r] = min_var;
    }
}

void vqf_eskf_t::_propagate_covariance(const mat3_t &avg_rot, float dt,
                                       float gyro_var, float bias_var)
{
    mat3_t avg_rot_at;
    mat3_mul_bt(avg_rot, avg_rot, avg_rot_at);

    mat3_t m;
    for (std::size_t i = 0; i < 9; ++i)
        m[i] = -avg_rot[i] * dt;

    mat3_t p00, p01, p10, p11;
    for (std::size_t r = 0; r < 3; ++r)
    {
        for (std::size_t c = 0; c < 3; ++c)
        {
            p00[r * 3 + c] = _p[r][c];
            p01[r * 3 + c] = _p[r][c + 3];
            p10[c * 3 + r] = _p[r][c + 3];
            p11[r * 3 + c] = _p[r + 3][c + 3];
        }
    }

    mat3_t t1, t2, t3;
    mat3_mul(m, p11, t1);
    for (std::size_t i = 0; i < 9; ++i)
        t2[i] = p01[i] + t1[i]; /* X01 = P01 + M * P11 */
    mat3_mul(m, p10, t1);
    mat3_mul_bt(t2, m, t3);

    const float q00_coeff = bias_var * square(dt) / 3.0f;
    const float q01_coeff = -0.5f * bias_var * dt;

    for (std::size_t r = 0; r < 3; ++r)
    {
        for (std::size_t c = 0; c < 3; ++c)
        {
            const std::size_t idx = r * 3 + c;
            const float r00 = ((p00[idx] + t1[idx]) + t3[idx]) +
                              (r == c ? gyro_var : 0.0f) + avg_rot_at[idx] * q00_coeff;
            const float r01 = t2[idx] + avg_rot[idx] * q01_coeff;
            const float r11 = p11[idx] + (r == c ? bias_var : 0.0f);

            _p[r][c] = r00;
            _p[r][c + 3] = r01;
            _p[c + 3][r] = r01;
            _p[r + 3][c + 3] = r11;
        }
    }
    _finish_covariance(_p);
    _diagnostics.status = PYRO_OK;
    _diagnostics.cholesky_failed = false;
}

void vqf_eskf_t::_compute_left_jacobian(const vector3_t &angle, mat3_t &jacobian) const
{
    const float squared = square(angle[0]) + square(angle[1]) + square(angle[2]);
    float first = 0.5f - squared / 24.0f;
    float second = 1.0f / 6.0f - squared / 120.0f;
    if (squared > 1.0e-4f)
    {
        const float magnitude = sqrtf(squared);
        float sin_m;
        float cos_m;
        if (_trig_valid)
        {
            sin_m = 2.0f * _trig_sin * _trig_cos;
            cos_m = square(_trig_cos) - square(_trig_sin);
        }
        else
        {
            sin_m = sinf(magnitude);
            cos_m = cosf(magnitude);
        }
        first = (1.0f - cos_m) / squared;
        second = (magnitude - sin_m) / (squared * magnitude);
    }
    const mat3_t skew{
        0.0f, -angle[2], angle[1],
        angle[2], 0.0f, -angle[0],
        -angle[1], angle[0], 0.0f};
    mat3_t skew_sq;
    mat3_mul(skew, skew, skew_sq);
    for (std::size_t i = 0; i < 9; ++i)
    {
        const float identity_value = (i % 4U == 0U) ? 1.0f : 0.0f;
        jacobian[i] = (identity_value + skew[i] * first) + skew_sq[i] * second;
    }
}

status_t vqf_eskf_t::_update_gyr(const vector3_t &gyr, float dt)
{
    const vector3_t unbiased = vec_sub(gyr, _state.bias);
    const vector3_t angle = vec_scale(unbiased, dt);
    if (!is_finite(norm(unbiased)) || !is_finite(norm(angle)))
        return PYRO_PARAM_ERROR;
    if (dt > 0.0f)
    {
        _trig_valid = false;
        const quaternion_t next_gyr =
            normalized(multiply(_state.gyr_quat,
                                rotation_step(angle, &_trig_sin, &_trig_cos)));
        _trig_valid = true;

        mat3_t jacobian;
        _compute_left_jacobian(angle, jacobian);

        const quaternion_t r_start = multiply(_state.acc_quat, _state.gyr_quat);
        mat3_t rot;
        arm_quaternion2rotation_f32(r_start.data(), rot.data(), 1);

        mat3_t avg_rot;
        mat3_mul(rot, jacobian, avg_rot);

        const float bias_rate = square(0.1f * deg_to_rad) / _config.bias_forgetting_time;
        const float gyro_variance = square(_config.gyro_noise_density * deg_to_rad) * dt;
        const float bias_variance = bias_rate * dt;

        _propagate_covariance(avg_rot, dt, gyro_variance, bias_variance);
        _state.gyr_quat = next_gyr;
    }
    if (_config.rest_bias_est_enabled)
    {
        (void)_rest_gyr_lp.process(gyr.data(), _state.rest_gyr_lp.data(), dt);
        const vector3_t deviation = vec_sub(gyr, _state.rest_gyr_lp);
        const float clip = _config.bias_clip * deg_to_rad;
        _state.rest_gyr_ok = norm(deviation) < _config.rest_th_gyr * deg_to_rad &&
            std::fabs(_state.rest_gyr_lp[0]) <= clip &&
            std::fabs(_state.rest_gyr_lp[1]) <= clip &&
            std::fabs(_state.rest_gyr_lp[2]) <= clip;
        if (!_state.rest_gyr_ok)
        {
            _state.rest_t = 0.0f;
            _state.rest_detected = false;
        }
    }
    return PYRO_OK;
}

void vqf_eskf_t::_reject_acc()
{
    _state.acc_rejected = true;
    ++_state.acc_rejections;
    _state.trusted_acc_t = _state.observation_t = 0.0f;
    _state.rest_t = 0.0f;
    _state.rest_detected = false;
    _acc_lp.reset();
}

status_t vqf_eskf_t::_update_acc(const vector3_t &acc, float dt)
{
    const float magnitude = norm(acc);
    _state.acc_confidence = 0.0f;
    if (magnitude <= std::numeric_limits<float>::min())
    {
        _reject_acc();
        return PYRO_WARNING;
    }
    const float norm_error = std::fabs(magnitude - gravity);
    if (norm_error > 3.0f * _config.acc_norm_tolerance)
    {
        _reject_acc();
        return PYRO_WARNING;
    }
    const vector3_t acc_inertial = rotate(_state.gyr_quat, acc);
    if (!_state.reference_initialized)
    {
        _state.acc_reference = acc_inertial;
        _state.reference_initialized = true;
    }
    const float gain = dt / (vibration_tau + dt);
    const vector3_t highpass = vec_sub(acc_inertial, _state.acc_reference);
    const float energy = square(highpass[0]) + square(highpass[1]) + square(highpass[2]);
    const float next_variance = _state.vibration_variance + gain * (energy - _state.vibration_variance);
    if (!is_finite(energy) || !is_finite(next_variance))
    {
        _state.reference_initialized = false;
        _state.vibration_variance = 0.0f;
        _reject_acc();
        return PYRO_WARNING;
    }
    _state.acc_reference = vec_add(_state.acc_reference, vec_scale(highpass, gain));
    _state.vibration_variance = next_variance;
    float confidence = 1.0f / (1.0f + square(norm_error / _config.acc_norm_tolerance) +
        _state.vibration_variance / square(_config.acc_vibration_tolerance));
    bool direction_rejected = false;
    if (_state.tilt_initialized)
    {
        const auto raw_direction = rotate(_state.acc_quat, vec_scale(acc_inertial, 1.0f / magnitude));
        const auto raw_error = inclination_error(raw_direction);
        const float variance = _p[0][0] + _p[1][1] + 2.0f * square(_config.acc_noise / magnitude);
        const float normalized_error = (square(raw_error[0]) + square(raw_error[1])) / variance;
        confidence /= 1.0f + normalized_error / _config.acc_nis_threshold;
        direction_rejected = normalized_error > _config.acc_nis_threshold;
    }
    _state.acc_confidence = std::clamp(confidence, 0.0f, 1.0f);
    if (!is_finite(confidence) ||
        confidence < min_acc_confidence || direction_rejected)
    {
        _reject_acc();
        return PYRO_WARNING;
    }
    _state.acc_rejected = false;
    if (_config.rest_bias_est_enabled)
    {
        (void)_rest_acc_lp.process(acc.data(), _state.rest_acc_lp.data(), dt);
        const auto deviation = vec_sub(acc, _state.rest_acc_lp);
        if (_state.rest_gyr_ok && norm(deviation) < _config.rest_th_acc &&
            norm_error < _config.rest_th_acc)
        {
            _state.rest_t += dt;
            _state.rest_detected = _state.rest_t >= _config.rest_min_t;
        }
        else
        {
            _state.rest_t = 0.0f;
            _state.rest_detected = false;
        }
    }
    (void)_acc_lp.process(acc_inertial.data(), _state.last_acc_lp.data(), dt);
    _state.trusted_acc_t += dt;
    _state.observation_t += dt;
    if (_state.trusted_acc_t < _config.acc_recovery_t)
    {
        _state.acc_rejected = true;
        ++_state.acc_rejections;
        return PYRO_WARNING;
    }
    if (!_state.tilt_initialized)
        return _initialize_tilt();
    if (_state.observation_t < _config.acc_update_period)
        return PYRO_OK;
    const float interval = _state.observation_t;
    _state.observation_t = 0.0f;
    const status_t result = _correct_acc(interval);
    if (result == PYRO_WARNING)
        _reject_acc();
    if (result != PYRO_OK)
        return result;
    if (_state.rest_detected && _config.rest_bias_est_enabled)
        return _correct_rest(interval);
    return PYRO_OK;
}

status_t vqf_eskf_t::_initialize_tilt()
{
    const float magnitude = norm(_state.last_acc_lp);
    if (!is_finite(magnitude) || magnitude <= std::numeric_limits<float>::min())
    {
        _reject_acc();
        return PYRO_WARNING;
    }
    const auto direction = rotate(_state.acc_quat, vec_scale(_state.last_acc_lp, 1.0f / magnitude));
    const auto next_acc = normalized(multiply(rotation_step(inclination_error(direction)), _state.acc_quat));
    for (std::size_t row = 0; row < 3; ++row)
        for (std::size_t col = 0; col < 6; ++col)
            _p[row][col] = _p[col][row] = 0.0f;
    _p[0][0] = _p[1][1] = square(_config.acc_noise / magnitude) / square(_state.acc_confidence);
    _p[2][2] = square(_config.attitude_sigma_init * deg_to_rad);
    _finish_covariance(_p);
    _state.acc_quat = next_acc;
    _state.tilt_initialized = true;
    _state.observation_t = 0.0f;
    return PYRO_OK;
}

status_t vqf_eskf_t::_correct_acc(float interval)
{
    const float magnitude = norm(_state.last_acc_lp);
    if (!is_finite(magnitude) || magnitude <= std::numeric_limits<float>::min())
        return PYRO_WARNING;
    const auto direction = rotate(_state.acc_quat, vec_scale(_state.last_acc_lp, 1.0f / magnitude));
    const auto residual = inclination_error(direction);
    const float correlation_scale = std::max(1.0f, _config.tau_acc / interval);
    const float r_acc = square(_config.acc_noise / magnitude) * correlation_scale /
        square(_state.acc_confidence);
    const status_t result = _correct_block(residual.data(), 2U, 0U, r_acc, true);
    if (result == PYRO_OK)
        ++_state.acc_corrections;
    return result;
}

status_t vqf_eskf_t::_correct_rest(float interval)
{
    const vector3_t residual = vec_sub(_state.rest_gyr_lp, _state.bias);
    const float variance = square(_config.bias_sigma_rest * deg_to_rad) *
        std::max(1.0f, 2.0f * _config.rest_filter_tau / interval);
    return _correct_block(residual.data(), 3U, 3U, variance, false);
}

status_t vqf_eskf_t::_correct_block(const float y[3], std::size_t m, std::size_t offset,
                                    float r_diag, bool acceleration)
{
    _diagnostics = {};
    if (!is_finite(r_diag) || r_diag <= 0.0f)
    {
        _diagnostics.status = PYRO_PARAM_ERROR;
        return PYRO_PARAM_ERROR;
    }
    for (std::size_t i = 0; i < m; ++i)
    {
        if (!is_finite(y[i]))
        {
            _diagnostics.status = PYRO_PARAM_ERROR;
            return PYRO_PARAM_ERROR;
        }
    }

    float s[3][3]{};
    float l[3][3]{};
    for (std::size_t i = 0; i < m; ++i)
        for (std::size_t j = 0; j < m; ++j)
            s[i][j] = _p[offset + i][offset + j] + (i == j ? r_diag : 0.0f);

    for (std::size_t i = 0; i < m; ++i)
    {
        for (std::size_t j = 0; j < i; ++j)
        {
            float sum = s[i][j];
            for (std::size_t k = 0; k < j; ++k)
                sum -= l[i][k] * l[j][k];
            l[i][j] = sum / l[j][j];
        }
        float diag = s[i][i];
        for (std::size_t k = 0; k < i; ++k)
            diag -= l[i][k] * l[i][k];
        if (!is_finite(diag) || diag <= 0.0f)
        {
            _diagnostics.cholesky_failed = true;
            _diagnostics.status = PYRO_ERROR;
            return PYRO_ERROR;
        }
        l[i][i] = sqrtf(diag);
    }

    float v[3]{};
    float nis = 0.0f;
    for (std::size_t i = 0; i < m; ++i)
    {
        float sum = y[i];
        for (std::size_t k = 0; k < i; ++k)
            sum -= l[i][k] * v[k];
        v[i] = sum / l[i][i];
        nis += v[i] * v[i];
    }
    _diagnostics.nis = nis;
    if (acceleration)
        _state.acc_nis = nis;
    if (!is_finite(nis))
    {
        _diagnostics.status = PYRO_ERROR;
        return PYRO_ERROR;
    }
    if (acceleration && nis > _config.acc_nis_threshold)
    {
        _diagnostics.status = PYRO_WARNING;
        return PYRO_WARNING;
    }

    float k_gain[6][3]{};
    for (std::size_t r = 0; r < 6; ++r)
    {
        float a[3]{};
        for (std::size_t i = 0; i < m; ++i)
        {
            float sum = _p[r][offset + i];
            for (std::size_t k = 0; k < i; ++k)
                sum -= l[i][k] * a[k];
            a[i] = sum / l[i][i];
        }
        for (std::size_t ii = m; ii > 0; --ii)
        {
            const std::size_t i = ii - 1U;
            float sum = a[i];
            for (std::size_t k = i + 1; k < m; ++k)
                sum -= l[k][i] * k_gain[r][k];
            k_gain[r][i] = sum / l[i][i];
        }
    }

    if (acceleration)
    {
        for (std::size_t c = 0; c < m; ++c)
            k_gain[2][c] = 0.0f;
        if (!_config.motion_bias_est_enabled || _state.rest_detected)
        {
            for (std::size_t r = 3; r < 6; ++r)
                for (std::size_t c = 0; c < m; ++c)
                    k_gain[r][c] = 0.0f;
        }
    }

    float delta[6]{};
    for (std::size_t r = 0; r < 6; ++r)
    {
        float sum = 0.0f;
        for (std::size_t c = 0; c < m; ++c)
            sum += k_gain[r][c] * y[c];
        delta[r] = sum;
    }
    const float angle = sqrtf(delta[0] * delta[0] + delta[1] * delta[1] + delta[2] * delta[2]);
    for (float d : delta)
    {
        if (!is_finite(d))
        {
            _diagnostics.status = PYRO_ERROR;
            return PYRO_ERROR;
        }
    }
    if (!is_finite(angle))
    {
        _diagnostics.status = PYRO_ERROR;
        return PYRO_ERROR;
    }

    const float scale = (angle > max_correction_angle) ? (max_correction_angle / angle) : 1.0f;
    for (std::size_t r = 0; r < 6; ++r)
        for (std::size_t c = 0; c < m; ++c)
            k_gain[r][c] *= scale;

    const float clip = _config.bias_clip * deg_to_rad;
    for (std::size_t r = 3; r < 6; ++r)
    {
        const float change = delta[r] * scale;
        const float candidate = _state.bias[r - 3] + change;
        if (change == 0.0f || std::fabs(candidate) <= clip)
            continue;
        const float bounded = std::clamp(candidate, -clip, clip);
        const float row_scale = std::clamp((bounded - _state.bias[r - 3]) / change, 0.0f, 1.0f);
        for (std::size_t c = 0; c < m; ++c)
            k_gain[r][c] *= row_scale;
    }

    for (std::size_t r = 0; r < 6; ++r)
    {
        float sum = 0.0f;
        for (std::size_t c = 0; c < m; ++c)
            sum += k_gain[r][c] * y[c];
        delta[r] = sum;
    }

    float khp[6][6];
    for (std::size_t r = 0; r < 6; ++r)
    {
        for (std::size_t c = 0; c < 6; ++c)
        {
            float sum = 0.0f;
            for (std::size_t k = 0; k < m; ++k)
                sum += k_gain[r][k] * _p[offset + k][c];
            khp[r][c] = sum;
        }
    }
    float ks[6][3];
    for (std::size_t r = 0; r < 6; ++r)
    {
        for (std::size_t j = 0; j < m; ++j)
        {
            float sum = 0.0f;
            for (std::size_t k = 0; k < m; ++k)
                sum += k_gain[r][k] * s[k][j];
            ks[r][j] = sum;
        }
    }
    float p_next[6][6];
    for (std::size_t r = 0; r < 6; ++r)
    {
        for (std::size_t c = 0; c < 6; ++c)
        {
            float kskt = 0.0f;
            for (std::size_t j = 0; j < m; ++j)
                kskt += ks[r][j] * k_gain[c][j];
            p_next[r][c] = _p[r][c] - khp[r][c] - khp[c][r] + kskt;
        }
    }
    _finish_covariance(p_next);

    const status_t injected = _inject_error(delta, p_next);
    _diagnostics.status = injected;
    return injected;
}

status_t vqf_eskf_t::_inject_error(const float delta[6], const float p_joseph[6][6])
{
    const vector3_t angle{delta[0], delta[1], delta[2]};
    _trig_valid = false;
    const auto next_acc =
        normalized(multiply(rotation_step(angle, &_trig_sin, &_trig_cos), _state.acc_quat));
    _trig_valid = true;
    const vector3_t next_bias{
        _state.bias[0] + delta[3],
        _state.bias[1] + delta[4],
        _state.bias[2] + delta[5]};
    if (!is_finite(next_acc) || !is_finite(next_bias))
        return PYRO_ERROR;

    mat3_t jacobian;
    _compute_left_jacobian(angle, jacobian);

    mat3_t p00, p01, p11;
    for (std::size_t r = 0; r < 3; ++r)
    {
        for (std::size_t c = 0; c < 3; ++c)
        {
            p00[r * 3 + c] = p_joseph[r][c];
            p01[r * 3 + c] = p_joseph[r][c + 3];
            p11[r * 3 + c] = p_joseph[r + 3][c + 3];
        }
    }

    mat3_t t1, r00, r01;
    mat3_mul(jacobian, p00, t1);
    mat3_mul_bt(t1, jacobian, r00);
    mat3_mul(jacobian, p01, r01);

    for (std::size_t r = 0; r < 3; ++r)
    {
        for (std::size_t c = 0; c < 3; ++c)
        {
            const std::size_t idx = r * 3 + c;
            _p[r][c] = r00[idx];
            _p[r][c + 3] = r01[idx];
            _p[c + 3][r] = r01[idx];
            _p[r + 3][c + 3] = p11[idx];
        }
    }
    _finish_covariance(_p);
    _state.acc_quat = next_acc;
    _state.bias = next_bias;
    return PYRO_OK;
}

void vqf_eskf_t::get_state(state_t &result) const
{
    result.quat = multiply(_state.acc_quat, _state.gyr_quat);
    result.bias = _state.bias;
    std::memcpy(result.error_covariance.data(), _p, sizeof(_p));
    float bound = 0.0f;
    for (std::size_t row = 0; row < 3; ++row)
    {
        float sum = 0.0f;
        for (std::size_t col = 0; col < 3; ++col)
        {
            const float val = _p[row + 3][col + 3];
            result.bias_covariance[row * 3 + col] = val;
            sum += std::fabs(val);
        }
        bound = std::max(bound, sum);
    }
    result.bias_sigma = sqrtf(bound);
    result.rest_detected = _state.rest_detected;
    result.rest_t = _state.rest_t;
    result.rest_gyr_lp = _state.rest_gyr_lp;
    result.rest_acc_lp = _state.rest_acc_lp;
    result.initialized = _state.tilt_initialized;
    result.consumed_gyr = _state.consumed_gyr;
    result.consumed_acc = _state.consumed_acc;
    result.updated_gyr = _state.updated_gyr;
    result.updated_acc = _state.updated_acc;
    result.acc_confidence = _state.acc_confidence;
    result.acc_nis = _state.acc_nis;
    result.acc_rejected = _state.acc_rejected;
    result.acc_corrections = _state.acc_corrections;
    result.acc_rejections = _state.acc_rejections;
    result.bias_diagnostics = _diagnostics;
}

vqf_eskf_t::state_t vqf_eskf_t::get_state() const
{
    state_t result;
    get_state(result);
    return result;
}

} // namespace pyro
