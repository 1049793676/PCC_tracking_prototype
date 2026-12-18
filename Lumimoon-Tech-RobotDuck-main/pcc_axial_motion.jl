# LSC-16 only accepts position + duration. This estimates its linear command
# interpolation, NOT measured servo position. All positions use pulse units.
mutable struct PCCAxialMotion
    start::Float64
    target::Int
    sent_at::Float64
    move_ms::Int
    velocity::Float64
    planned_at::Float64
end
PCCAxialMotion(pulse::Integer, now::Real) =
    PCCAxialMotion(Float64(pulse), pulse, Float64(now), 150, 0.0, Float64(now))

function axial_position_estimate(s::PCCAxialMotion, now::Real)
    fraction = clamp((now-s.sent_at)/(s.move_ms/1000), 0.0, 1.0)
    s.start + fraction*(s.target-s.start)
end

function axial_motion_command(s::PCCAxialMotion, requested::Real, future::Real,
                              reference_rate::Real, now::Real;
                              update_interval_s::Real, catchup_s::Real=0.20,
                              max_speed_deg_s::Real=60.0,
                              acceleration_deg_s2::Real=180.0)
    all(isfinite, (requested, future, reference_rate, now, update_interval_s,
                   catchup_s, max_speed_deg_s, acceleration_deg_s2)) ||
        error("轴向动态指令包含无效数值")
    500 <= requested <= 2500 && 500 <= future <= 2500 ||
        error("轴向目标超出 500～2500")
    catchup_s > 0 && max_speed_deg_s > 0 && acceleration_deg_s2 > 0 &&
        update_interval_s >= 0 || error("轴向动态速度参数必须为正")
    estimate = axial_position_estimate(s, now)
    pulse_per_deg = 2000/300
    speed_cap = max_speed_deg_s*pulse_per_deg
    dt = clamp(now-s.planned_at, 0.0, 0.1)
    # When the previous interpolation has finished, start the next command
    # from rest instead of carrying its historical velocity indefinitely.
    prior_velocity = now-s.sent_at >= s.move_ms/1000 ? 0.0 : s.velocity
    desired_velocity = clamp(reference_rate + (requested-estimate)/catchup_s,
                             -speed_cap, speed_cap)
    dv = acceleration_deg_s2*pulse_per_deg*dt
    velocity = clamp(desired_velocity, prior_velocity-dv, prior_velocity+dv)
    distance = future-estimate
    # At reversal, do not extrapolate beyond the reference in the old direction.
    if abs(velocity) < 1e-8 || velocity*distance <= 0
        velocity = 0.0
    end
    floor_ms = clamp(ceil(Int, 1250*update_interval_s), 20, 250)
    if velocity == 0
        target, move_ms = round(Int, estimate), floor_ms
    else
        move_ms = clamp(ceil(Int, 1000*abs(distance/velocity)), floor_ms, 500)
        travel = min(abs(distance), abs(velocity)*move_ms/1000)
        target = clamp(round(Int, estimate+sign(distance)*travel), 500, 2500)
        # Rounding a sub-pulse move must not violate the configured speed cap.
        move_ms = max(move_ms, ceil(Int, 1000*abs(target-estimate)/speed_cap))
    end
    actual_velocity = (target-estimate)/(move_ms/1000)
    timing_changed = abs(move_ms-s.move_ms) >= max(10, 0.1*s.move_ms)
    send = target != s.target || (abs(target-estimate) >= 0.5 && timing_changed)
    (; target, move_ms, velocity=actual_velocity, estimate, send)
end

function commit_axial_command!(s::PCCAxialMotion, command, sent_at::Real)
    s.start = command.estimate
    s.target = command.target
    s.move_ms = command.move_ms
    s.velocity = command.velocity
    s.sent_at = Float64(sent_at)
    s.planned_at = Float64(sent_at)
    nothing
end
