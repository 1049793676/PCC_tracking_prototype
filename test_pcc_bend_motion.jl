using Test
include(joinpath(@__DIR__, "Lumimoon-Tech-RobotDuck-main", "pcc_bend_motion.jl"))

command(s, goal, t; horizon_s=0.1, max_rpm=100.0, slew=150.0,
        lower=-2000, upper=2000, lead_ticks=800) = bend_motion_command(s, goal, t;
    horizon_s, max_rpm, acceleration_rpm_s=slew, lower, upper, lead_ticks)

@testset "distance, speed quantization and limits" begin
    s = PCCBendMotion(0, 0)
    small = command(s, 20, 1; slew=10000.0)
    large = command(s, 200, 1; slew=10000.0)
    @test 0.732 <= small.rpm < large.rpm <= 100
    @test abs(small.rpm - 20*60/(4096*0.1)) < 0.732
    @test command(s, 200, 1; horizon_s=0.2, slew=10000.0).rpm < large.rpm
    @test command(s, 10000, 1; slew=10000.0).target == 800
    @test command(s, -10000, 1; lower=-50).target == -50
    @test command(s, 10000, 1; upper=50).target == 50
    @test command(s, 10000, 1; max_rpm=20).rpm <= 20
    @test command(s, 0, 1).rpm > 0 # protocol zero can mean unlimited, never send it
end

@testset "speed-only updates, ramp and reversals" begin
    s = PCCBendMotion(0, 0)
    c = command(s, 400, 0.05)
    @test c.rpm <= 150*0.05 + 0.732
    commit_bend_command!(s, c, 0.05)
    c2 = command(s, 400, 0.1)
    @test c2.send && c2.target == c.target && c2.rpm > c.rpm
    @test c2.rpm-c.rpm <= 150*0.05 + 0.732
    @test !command(s, 400, 0.05).send
    reverse = command(s, -400, 0.1)
    @test reverse.direction == -1 && reverse.rpm == 0.732
    @test s.target == 400 && s.direction == 1 # proposals/rejected sends cannot mutate state
    commit_bend_command!(s, reverse, 0.1)
    @test s.target == -400 && s.direction == -1
end

@testset "prediction, encoder correction and stalled motor" begin
    s = PCCBendMotion(0, 0)
    commit_bend_command!(s, command(s, 100, 0.05), 0.05)
    predict_bend!(s, 0.1, -2000, 2000, 800)
    @test 0 < s.estimate < 100
    before = s.estimate
    correct_bend!(s, 0)
    @test s.estimate == before # new reading doesn't directly jump the estimate
    s.rpm = 0
    predict_bend!(s, 0.15, -2000, 2000, 800)
    @test 0 < s.estimate < before
    predict_bend!(s, 10.0, -2000, 2000, 800)
    @test abs(s.estimate) < 1e-6

    # Constant error + no shaft movement must never accumulate goals past the
    # last measured position's lead bound, even with rapid control updates.
    s = PCCBendMotion(0, 0)
    for k in 1:1000
        now = k*0.01
        predict_bend!(s, now, -2000, 2000, 800)
        k % 25 == 0 && correct_bend!(s, 0)
        c = command(s, s.estimate + 100, now)
        @test -800 <= c.target <= 800
        @test -800 <= s.estimate <= 800
        c.send && commit_bend_command!(s, c, now)
    end

    # Motion is interpolated between queries, rather than staircase updates.
    s = PCCBendMotion(0, 0)
    estimates = Float64[]
    targets = Int[]
    for k in 1:5
        now = k*0.04
        predict_bend!(s, now, -2000, 2000, 800)
        c = command(s, s.estimate+100, now)
        push!(estimates, s.estimate); push!(targets, c.target)
        commit_bend_command!(s, c, now)
    end
    @test all(diff(estimates) .> 0)
    @test all(diff(targets) .> 0)
    # Even a very long gap cannot extrapolate beyond the commanded target.
    predict_bend!(s, 100.0, -2000, 2000, 800)
    @test s.estimate <= s.target
end
