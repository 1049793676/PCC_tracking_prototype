using Test
include(joinpath(@__DIR__, "Lumimoon-Tech-RobotDuck-main", "pcc_axial_motion.jl"))

plan(s, target, future, rate, t; interval=0.05, kwargs...) =
    axial_motion_command(s, target, future, rate, t; update_interval_s=interval, kwargs...)

@testset "axial dynamic duration and bounded velocity" begin
    s = PCCAxialMotion(1500, 0)
    c = plan(s, 1510, 1520, 100, 0.05)
    @test c.send && 1500 < c.target <= 1520
    @test 20 <= c.move_ms <= 500
    @test abs(c.velocity) <= 180*(2000/300)*0.05 + 1
    @test s.target == 1500 # plan alone cannot commit a failed command
    commit_axial_command!(s, c, 0.05)
    @test axial_position_estimate(s, 0.05) == 1500
    @test axial_position_estimate(s, 0.05+c.move_ms/2000) ≈ (1500+c.target)/2
    @test axial_position_estimate(s, 5) == c.target
    small = plan(PCCAxialMotion(1500,0), 1501, 1502, 1, 0.05)
    large = plan(PCCAxialMotion(1500,0), 1600, 1650, 300, 0.05)
    @test abs(small.velocity) < abs(large.velocity)
    @test small.move_ms != large.move_ms
    for goal in (500.0, 2500.0), interval in (0.001, 0.05, 0.5, 2.0)
        c = plan(PCCAxialMotion(1500,0), goal, goal, 0, 0.1; interval)
        @test 500 <= c.target <= 2500
        @test 20 <= c.move_ms <= 500
        @test abs(c.velocity) <= 60*2000/300 + 1e-9
    end
    @test_throws ErrorException plan(s, NaN, 1500, 0, 1)
    @test_throws ErrorException plan(s, 1500, 2501, 0, 1)
    @test_throws ErrorException plan(s, 1500, 1500, 0, 1; catchup_s=0)
    at_rest = plan(PCCAxialMotion(1500,0), 1500, 1500, 0, 1)
    @test !at_rest.send
end

@testset "ramps, reversals, corners and irregular sampling" begin
    profiles = (
        t -> (1500+100sin(t), 100cos(t)),
        t -> (1500+70sin(t)+30sin(3t), 70cos(t)+90cos(3t)),
        t -> t <= 3 ? (1500+100t,100.0) : t <= 6 ? (1800-100(t-3),-100.0) : (1500.0,0.0))
    for profile in profiles
        s = PCCAxialMotion(1500,0)
        durations = Int[]; speeds = Float64[]; t=0.0
        for k in 1:240
            dt = (0.04,0.06,0.05,0.09)[mod1(k,4)]
            t += dt
            ref, rate = t <= 10 ? profile(t) : (1500.0,0.0)
            future = t <= 10 ? profile(t+max(0.1,1.5dt))[1] : 1500.0
            c = plan(s, ref, future, rate, t; interval=dt)
            @test isfinite(c.velocity)
            @test 500 <= c.target <= 2500
            @test abs(c.velocity) <= 400+1e-9
            if c.send
                commit_axial_command!(s,c,t)
                push!(durations,c.move_ms); push!(speeds,c.velocity)
            end
        end
        @test length(unique(durations)) > 3
        @test any(>(0), speeds) && any(<(0), speeds)
        @test abs(axial_position_estimate(s,t)-1500) < 2
    end
end

# Exercise the production A-command sender without loading Makie or opening USB.
module AxialSenderHarness
include(joinpath(@__DIR__, "Lumimoon-Tech-RobotDuck-main", "pcc_axial_motion.jl"))
mutable struct FakePort
    commands::Vector{String}
    fail::Bool
end
function send_line!(sp::FakePort, line)
    push!(sp.commands,line)
end
function wait_line!(sp::FakePort, predicate; kwargs...)
    line = sp.fail ? "ERR,AXIAL" : "ACK," * sp.commands[end]
    predicate(line) || error("unexpected reply")
    line
end
src = read(joinpath(@__DIR__, "Lumimoon-Tech-RobotDuck-main", "dual_imu_feetech_test.jl"),String)
a = first(findfirst("function send_axial_motion!", src))
b = first(findfirst("# 手动四电机 +", src))
include_string(@__MODULE__, src[a:prevind(src,b)])
end

@testset "axial sender commit and failure semantics" begin
    h = AxialSenderHarness
    sp = h.FakePort(String[], false)
    s = h.PCCAxialMotion(1500,0)
    cmd = (target=1510, move_ms=100, velocity=100.0, estimate=1500.0, send=true)
    @test h.send_axial_motion!(sp,2,s,cmd)
    @test only(sp.commands) == "A,2,1510,100"
    @test s.target == 1510 && s.move_ms == 100
    @test !h.send_axial_motion!(sp,2,s,merge(cmd,(send=false,)))
    @test length(sp.commands) == 1
    sp.fail = true
    @test_throws ErrorException h.send_axial_motion!(sp,2,s,merge(cmd,(target=1600,)))
    @test s.target == 1510
end
