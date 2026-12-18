using Test
include(joinpath(@__DIR__, "Lumimoon-Tech-RobotDuck-main", "dual_imu_feetech_test.jl"))

# Offline only: no serial connection, window, or motor command.
@testset "generated PCC reference timing and interpolation" begin
    for shape in (:circle, :rectangle, :wave_circle)
        ref = make_pcc_reference(; shape)
        @test ref.duration == 154.0
        @test ref.approach_end_s == 30.0
        @test ref.track_start_s == 34.0
        @test ref.start_slow_s == 4.0
        @test length(ref.times) == length(ref.bend[1])
        for i in eachindex(ref.times)
            sample = ref.at(ref.times[i])
            for j in 1:2
                @test isapprox(sample.bend[j], ref.bend[j][i]; atol=1e-8)
                @test isapprox(sample.axial[j], ref.axial[j][i]; atol=1e-8)
            end
        end
        stops = shape == :rectangle ? (34., 64., 94., 124., 154.) : (34., 154.)
        for t in stops
            sample = ref.at(t)
            @test all(iszero, (sample.bend_rate..., sample.axial_rate...))
            @test all(isapprox.(ref.at(t-1e-6).bend, ref.at(t+1e-6).bend; atol=1e-6))
            @test all(isapprox.(ref.at(t-1e-6).axial, ref.at(t+1e-6).axial; atol=1e-6))
        end
    end
end

@testset "spatial wave circle stays within actuator limits" begin
    ref = make_wave_circle_reference(; bend_sides=(-1, -1), wave_height_mm=15.0)
    path = ref.state.target_trajectory
    ys = getindex.(path, 2)
    @test maximum(ys) - minimum(ys) > 25.0
    @test maximum(abs.(Float64.(path[1] .- path[end]))) < 1e-3
    @test all(x -> 0.0 <= x <= MAX_ROPE_DRIVE, ref.state.rope_drive_history)
    @test all(x -> -150.0 <= x <= 150.0, ref.state.axial_rotation_history)
    @test maximum(abs, reduce(vcat, ref.axial)) <= 150.0
end
