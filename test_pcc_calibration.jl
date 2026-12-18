using Test

# Run the actual calibration function with a virtual clock/servo. No hardware.
module CalibrationHarness
const TICKS_PER_TURN = 4096
const clock = Ref(0.0)
time() = clock[]
sleep(seconds) = (clock[] += seconds; nothing)
mutable struct FakePort
    origin::Int
    target::Int
    commands::Vector{String}
    polls::Vector{Float64}
    settle_s::Float64
    sent_at::Float64
    stall::Bool
    lost_ack::Bool
end
FakePort(; settle_s=0.5, stall=false, lost_ack=false) =
    FakePort(3156,3156,String[],Float64[],settle_s,0.0,stall,lost_ack)
servo_mode!(::FakePort, id) = 0
enable_servo_multiturn!(::FakePort, id) = 0
servo_position!(sp::FakePort, id) = sp.origin
function servo_position_or_nothing!(sp::FakePort, id; kwargs...)
    push!(sp.polls,time())
    moving_out = sp.target != sp.origin
    moving_out && sp.stall && return sp.origin
    time()-sp.sent_at >= sp.settle_s && return sp.target
    nothing # transient feedback timeouts must not abort calibration
end
function send_line!(sp::FakePort, command)
    push!(sp.commands,command)
    sp.target = parse(Int,split(command,',')[3])
    sp.sent_at = time()
end
function wait_line!(sp::FakePort,predicate; kwargs...)
    sp.lost_ack && length(sp.commands) == 1 && error("lost outbound ACK")
    "ACK,"*sp.commands[end]
end
fresh_imu!(sp::FakePort,id) = sp.target == sp.origin ? 0.0 : 10.0
fresh_imu_pair!(sp::FakePort) = (imu1=0.0, imu2=fresh_imu!(sp,2))
imu_z_bend_deg(q; kwargs...) = q
imu_planar_difference_deg(qbase,q; kwargs...) = q-qbase
source = read(joinpath(@__DIR__,"Lumimoon-Tech-RobotDuck-main","dual_imu_feetech_test.jl"),String)
a = first(findfirst("function calibrate_imu_servo!",source))
b = first(findfirst("function make_imu_feedback_plot",source))
include_string(@__MODULE__,source[a:prevind(source,b)])
end

@testset "calibration speed, consistent goal and return" begin
    h=CalibrationHarness
    for relative in (nothing,1)
        h.clock[]=0
        sp=h.FakePort(settle_s=6.0) # longer than the old fixed 5 s deadline
        cal=h.calibrate_imu_servo!(sp; servo_id=relative===nothing ? 1 : 2,
            imu_id=relative===nothing ? 1 : 2, relative_to_imu_id=relative)
        id=relative===nothing ? 1 : 2
        @test sp.commands == ["P,$id,3656,20.0","P,$id,3156,20.0"]
        @test cal.origin == 3156 && cal.deg_per_tick ≈ 0.02
        @test h.clock[] >= 12
        @test all(diff(sp.polls) .>= 0.25)
    end
    # Travel-based budget extends beyond the caller's minimum at low RPM.
    h.clock[]=0
    sp=h.FakePort(settle_s=8.0)
    @test h.calibrate_imu_servo!(sp; speed_rpm=1.0,move_timeout_s=1.0).origin == 3156
    @test h.clock[] >= 16
end

@testset "calibration failures retain return attempt and diagnostics" begin
    h=CalibrationHarness
    h.clock[]=0
    sp=h.FakePort(settle_s=0.0,stall=true)
    err=try h.calibrate_imu_servo!(sp); nothing catch e; e end
    @test err isa ErrorException
    msg=sprint(showerror,err)
    @test occursin("点动未到位",msg)
    @test occursin("3656",msg) && occursin("3156",msg) && occursin("500",msg)
    @test sp.commands[end] == "P,1,3156,20.0"
    h.clock[]=0
    sp=h.FakePort(settle_s=0.0,lost_ack=true)
    @test_throws ErrorException h.calibrate_imu_servo!(sp)
    @test sp.commands[end] == "P,1,3156,20.0"
    for opts in ((speed_rpm=51.0,), (move_timeout_s=0.0,), (position_poll_s=0.1,))
        sp=h.FakePort()
        @test_throws ErrorException h.calibrate_imu_servo!(sp;opts...)
        @test isempty(sp.commands)
    end
end
