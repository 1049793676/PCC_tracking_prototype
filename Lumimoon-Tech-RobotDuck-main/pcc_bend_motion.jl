# Position prediction is only a command-based estimate, never encoder feedback.
# No serial/plot dependencies: usable in offline control checks.
mutable struct PCCBendMotion
    estimate::Float64
    feedback::Float64
    correction::Float64
    target::Int
    rpm::Float64
    updated_at::Float64
    sent_at::Float64
    direction::Int
end
PCCBendMotion(position::Real, now::Real) = PCCBendMotion(
    Float64(position), Float64(position), 0.0, round(Int, position),
    0.0, Float64(now), Float64(now), 0)

function predict_bend!(s::PCCBendMotion, now::Real, lower, upper, lead_ticks;
                       correction_s::Real=0.15)
    dt = max(0.0, Float64(now) - s.updated_at)
    # After a long pause do not assume the motor kept moving at its speed cap.
    travel = s.rpm * 4096 / 60 * min(dt, 0.1)
    s.estimate += clamp(s.target - s.estimate, -travel, travel)
    correction = s.correction * (1 - exp(-dt / correction_s))
    s.estimate += correction
    s.correction -= correction
    s.estimate = clamp(s.estimate, max(lower, s.feedback-lead_ticks),
                                  min(upper, s.feedback+lead_ticks))
    s.updated_at = Float64(now)
    s.estimate
end

function correct_bend!(s::PCCBendMotion, position::Real)
    s.feedback = Float64(position)
    # Replace the innovation on each reading; never accumulate old errors.
    s.correction = s.feedback - s.estimate
    nothing
end

function bend_motion_command(s::PCCBendMotion, requested::Real, now::Real;
                             horizon_s::Real, max_rpm::Real,
                             acceleration_rpm_s::Real, lower, upper, lead_ticks)
    # A stalled motor must not produce an unbounded train of advancing goals.
    lo = max(lower, ceil(Int, s.feedback-lead_ticks))
    hi = min(upper, floor(Int, s.feedback+lead_ticks))
    target = clamp(round(Int, requested), lo, hi)
    distance = target - s.estimate
    direction = abs(distance) < 0.5 ? 0 : Int(sign(distance))
    desired_rpm = abs(distance) * 60 / (4096 * horizon_s)
    step = acceleration_rpm_s * clamp(now-s.sent_at, 0.0, 0.1)
    # Reversals start at the lowest protocol speed instead of inheriting a
    # large cap from the opposite direction. This is not a physical brake model.
    reversing = direction != 0 && s.direction != 0 && direction != s.direction
    rpm = reversing ? 0.732 : clamp(desired_rpm, max(0.0, s.rpm-step), s.rpm+step)
    units_max = max(1, floor(Int, max_rpm / 0.732))
    units = clamp(round(Int, rpm / 0.732), 1, units_max)
    (; target, rpm=units*0.732, direction,
       limited=target != round(Int, requested),
       send=target != s.target || abs(units*0.732-s.rpm) > 0.1)
end

function commit_bend_command!(s::PCCBendMotion, command, now::Real)
    # Call only once the bridge accepted the write; not proof of servo arrival.
    s.target = command.target
    # Some transports acknowledge only the accepted target. Preserve the
    # current motion state when optional fields are absent.
    hasproperty(command, :rpm) && (s.rpm = command.rpm)
    s.sent_at = Float64(now)
    hasproperty(command, :direction) && (s.direction = command.direction)
    nothing
end
