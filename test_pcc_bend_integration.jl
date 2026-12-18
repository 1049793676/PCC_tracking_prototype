# Offline controller exercise: every hardware call is dispatched to FakeBendPort.
# No serial port is opened and no motor command leaves this process.
using Test
include(joinpath(@__DIR__, "Lumimoon-Tech-RobotDuck-main", "dual_imu_feetech_test.jl"))
mutable struct FakeBendPort
    commands::Vector{String}
    samples::Int
    queries::Int
    ack::String
    stop::Any
end

servo_mode!(::FakeBendPort, id::Integer) = 0
enable_servo_multiturn!(::FakeBendPort, id::Integer) = 0
function servo_position!(sp::FakeBendPort, id::Integer; kwargs...)
    sp.queries += 1
    0 # deliberately stalled, to check bounded goals
end
function send_line!(sp::FakeBendPort, cmd::AbstractString)
    push!(sp.commands, cmd)
    fields = split(cmd, ',')
    sp.ack = "ACK," * join(fields, ',')
    nothing
end
function wait_line!(sp::FakeBendPort, predicate; kwargs...)
    predicate(sp.ack) || error("Unexpected mock ACK: $(sp.ack)")
    sp.ack
end
function fresh_imu_pair!(sp::FakeBendPort; kwargs...)
    sleep(0.03)
    sp.samples += 1
    sp.samples >= 20 && sp.stop()
    q = [sqrt(0.5), 0.0, sqrt(0.5), 0.0]
    (imu1=q, imu2=copy(q))
end

@testset "dual controller dynamic and legacy commands" begin
    for dynamic in (true, false)
        sp = FakeBendPort(String[], 0, 0, "", () -> nothing)
        cal1 = (servo_id=1, imu_id=1, measurement=:gravity_z,
                quaternion_convention=:sensor_to_world, world_down_sign=-1,
                origin=0, deg_per_tick=0.02)
        cal2 = merge(cal1, (servo_id=2, imu_id=2, measurement=:planar_difference,
                            relative_to_imu_id=1, deg_per_tick=-0.02))
        control = dual_imu_feedback!(sp, cal1, cal2;
            first_target_deg=10.0, second_target_deg=10.0, assume_axial_fixed=true,
            speed_rpm=(50.0, 50.0), kp=(0.26,0.25), ki=(0.015,0.015),
            kd=(0.003,0.003), bend_dynamic_motion=dynamic, loop_pause=0.001,
            show_window=false)
        sp.stop = () -> (control.stop_button.clicks[] += 1)
        control.start_button.clicks[] += 1
        @test timedwait(() -> sp.samples >= 20 || control.state[] == 3, 60.0) == :ok
        @test timedwait(() -> control.state[] in (0,3), 5.0) == :ok
        @test control.state[] == 0
        @test sp.queries >= 4
        parsed = [split(c, ',') for c in sp.commands if startswith(c, "P,")]
        @test length(parsed) >= 4
        goals = parse.(Int, getindex.(parsed, 3)) # targets must remain integer text
        @test maximum(abs, goals) <= 800
        # Stop/hold commands use the old explicit speed cap; inspect moving goals.
        moving = [p for p in parsed if parse(Int, p[3]) != 0]
        rpms = parse.(Float64, getindex.(moving, 4))
        @test !isempty(rpms)
        @test all(v -> 0 < v <= 50, rpms)
        @test dynamic ? any(v -> v < 49, rpms) : all(==(50), rpms)
        @test any(p -> p[2] == "1" && parse(Int,p[3]) > 0, moving)
        @test any(p -> p[2] == "2" && parse(Int,p[3]) < 0, moving)
    end
end

@testset "trajectory axial dynamic and legacy dispatch" begin
    template = make_circle_reference(bend_sides=(-1,-1))
    # Keep the mock arm straight while exercising opposite axial directions.
    reference = merge(template, (at=t -> (bend=(0.0,0.0), axial=(4min(t,10),-3min(t,10)),
        bend_rate=(0.0,0.0), axial_rate=t < 10 ? (4.0,-3.0) : (0.0,0.0)),))
    for dynamic in (true,false)
        sp = FakeBendPort(String[],0,0,"",() -> nothing)
        cal1 = (servo_id=1, imu_id=1, measurement=:gravity_z,
                quaternion_convention=:sensor_to_world, world_down_sign=-1,
                origin=0, deg_per_tick=0.02)
        cal2 = merge(cal1,(servo_id=2, imu_id=2, measurement=:planar_difference,
                          relative_to_imu_id=1, deg_per_tick=-0.02))
        control = dual_imu_feedback!(sp,cal1,cal2; circle_reference=reference,
            axial_dynamic_motion=dynamic, axial_manual_move_ms=150,
            axial_signs=(-1,1), show_window=false, loop_pause=0.001)
        q = [sqrt(0.5),0.0,sqrt(0.5),0.0]
        control.imu_baseline[] = (imu1=q,imu2=copy(q))
        sp.stop = () -> (control.stop_button.clicks[] += 1)
        control.start_button.clicks[] += 1
        @test timedwait(() -> sp.samples >= 20 || control.state[] == 3,60.0) == :ok
        @test timedwait(() -> control.state[] in (0,3),5.0) == :ok
        @test control.state[] == 0
        commands = [split(c,',') for c in sp.commands if startswith(c,"A,")]
        @test !isempty(commands)
        @test Set(getindex.(commands,2)) == Set(["1","2"])
        @test all(p -> 500 <= parse(Int,p[3]) <= 1500, commands)
        durations = parse.(Int,getindex.(commands,4))
        @test all(ms -> 20 <= ms <= 5000,durations)
        @test dynamic ? any(!=(150),durations) : all(==(150),durations)
    end
end
