import time
import numpy as np
import mujoco
import mujoco.viewer
import matplotlib.pyplot as plt

# robot and experiment settings (change values here for testing)
voltage = 48            # 24 or 48 V depending on motor version
total_mass = 2.5        # TOTAL mass per one pair of legs [kg] (including all 4 motors and leg parts!)
femur_len = 0.14        # upper leg length hip to knee [m]
tibia_len = 0.15        # lower leg length knee to foot [m]
drop_h = 0.65           # starting height for drop test [m]
capstan_knee = True     # True = knee motors inside torso (capstan), False = motors directly on knees

# DAMIAO DM-J4310-2EC V1.2 motor paramters from datasheet
motor_mass = 0.306      # single motor weight [kg]
peak_tau = 12.5         # max torque [Nm] at 20A
cont_tau = 3.5          # continuous torque [Nm]
armature = 0.0038       # rotor inertia reflected thru gearbox N^2 * J_rotor [kg*m^2]
damping = 0.03          # viscous friction in gearbox [Nm*s/rad]
friction_loss = 0.15    # static friction [Nm]

# speed and back-emf constants depend on battery voltage

omega_max_48 = 47.12 # ~450 rpm at 48V
omega_max_24 = 23.04 # no load speed [rad/s] (~220 rpm)


if voltage == 24:
    omega_max = omega_max_24
    bemf_slope = 0.56 # torque drop slope [Nm / (rad/s)]
else:
    omega_max = omega_max_48
    bemf_slope = 0.265

# subtract 4 motors (1.224 kg) and leg bones (0.210 kg) from total_mass to get bare chassis mass
leg_bones_mass = 0.210
chassis_mass = total_mass - (4 * motor_mass) - leg_bones_mass
if chassis_mass < 0.05:
    raise ValueError(f"total_mass ({total_mass} kg) is too low! 4 motors + legs already weigh {4 * motor_mass + leg_bones_mass:.3f} kg.")


def make_xml():
    # build visual and mass elements depending on knee motor placement
    if capstan_knee:
        # knee motors sit inside the torso, light pulley + tendon on the leg
        torso_knee_motors = f"""
            <geom name="r_knee_motor_torso" type="cylinder" pos="0.032 -0.015 0.005" size="0.0285 0.023" euler="90 0 0" mass="{motor_mass}" rgba="0.1 0.35 0.45 1"/>
            <geom name="l_knee_motor_torso" type="cylinder" pos="-0.032 0.015 0.005" size="0.0285 0.023" euler="90 0 0" mass="{motor_mass}" rgba="0.1 0.35 0.45 1"/>
        """
        r_knee_hw = f"""
            <geom name="r_capstan_pulley" type="cylinder" size="0.018 0.008" euler="90 0 0" mass="0.015" rgba="0.75 0.75 0.75 1"/>
            <geom name="r_tibia" type="capsule" size="0.010" fromto="0 0 0 0 0 {-tibia_len}" mass="0.030" rgba="0.9 0.5 0.1 1"/>
        """
        l_knee_hw = f"""
            <geom name="l_capstan_pulley" type="cylinder" size="0.018 0.008" euler="90 0 0" mass="0.015" rgba="0.75 0.75 0.75 1"/>
            <geom name="l_tibia" type="capsule" size="0.010" fromto="0 0 0 0 0 {-tibia_len}" mass="0.030" rgba="0.9 0.5 0.1 1"/>
        """
        r_cable = f'<geom name="r_cable" type="capsule" size="0.0015" fromto="0 0.012 0 {femur_len} 0.012 0" mass="0.001" contype="0" conaffinity="0" rgba="0.1 0.1 0.1 1"/>'
        l_cable = f'<geom name="l_cable" type="capsule" size="0.0015" fromto="0 0.012 0 {-femur_len} 0.012 0" mass="0.001" contype="0" conaffinity="0" rgba="0.1 0.1 0.1 1"/>'
        femur_m = 0.059
    else:
        # knee motors are mounted directly on the knee joints
        torso_knee_motors = ""
        r_knee_hw = f"""
            <geom name="r_knee_motor" type="cylinder" size="0.0285 0.023" euler="90 0 0" mass="{motor_mass}" rgba="0.1 0.35 0.45 1"/>
            <geom name="r_tibia" type="capsule" size="0.010" fromto="0 0 0 0 0 {-tibia_len}" mass="0.045" rgba="0.9 0.5 0.1 1"/>
        """
        l_knee_hw = f"""
            <geom name="l_knee_motor" type="cylinder" size="0.0285 0.023" euler="90 0 0" mass="{motor_mass}" rgba="0.1 0.35 0.45 1"/>
            <geom name="l_tibia" type="capsule" size="0.010" fromto="0 0 0 0 0 {-tibia_len}" mass="0.045" rgba="0.9 0.5 0.1 1"/>
        """
        r_cable = ""
        l_cable = ""
        femur_m = 0.060

    xml_str = f"""
    <mujoco model="damiao_j4310_drop_rig">
        <option timestep="0.001" gravity="0 0 -9.81" integrator="implicitfast"/>
        
        <default>
            <joint damping="{damping}" armature="{armature}" frictionloss="{friction_loss}"/>
            <geom contype="1" conaffinity="1" friction="0.8 0.005 0.0001"/>
        </default>

        <worldbody>
            <geom name="floor" type="plane" size="2 2 0.1" rgba="0.85 0.85 0.85 1"/>
            <light pos="0 -2 3" dir="0 0.5 -1"/>

            <!-- main body constrained to vertical Z rail (semi-transparent to see motors inside) -->
            <body name="torso" pos="0 0 {drop_h}">
                <joint name="z_rail" type="slide" axis="0 0 1" armature="0" damping="0.05" frictionloss="0"/>
                <geom type="box" size="0.08 0.08 0.04" mass="{chassis_mass}" rgba="0.2 0.5 0.8 0.45"/>
                {torso_knee_motors}

                <!-- RIGHT LEG (+X direction, femur goes out and tibia goes down) -->
                <body name="r_hip_mount" pos="0.085 0 0">
                    <!-- hip pitch motor -->
                    <geom type="cylinder" size="0.0285 0.023" euler="90 0 0" mass="{motor_mass}" rgba="0.15 0.15 0.15 1"/>
                    <joint name="r_hip" type="hinge" axis="0 1 0" range="-140 140"/>
                    <geom name="r_femur" type="capsule" size="0.012" fromto="0 0 0 {femur_len} 0 0" mass="{femur_m}" rgba="0.8 0.2 0.2 1"/>
                    {r_cable}

                    <body name="r_knee_joint" pos="{femur_len} 0 0">
                        <joint name="r_knee" type="hinge" axis="0 1 0" range="-150 150"/>
                        {r_knee_hw}
                        <site name="r_foot" pos="0 0 {-tibia_len}" size="0.012" type="sphere" rgba="0 1 0 1"/>
                    </body>
                </body>

                <!-- LEFT LEG (-X direction, mirrored) -->
                <body name="l_hip_mount" pos="-0.085 0 0">
                    <geom type="cylinder" size="0.0285 0.023" euler="90 0 0" mass="{motor_mass}" rgba="0.15 0.15 0.15 1"/>
                    <joint name="l_hip" type="hinge" axis="0 1 0" range="-140 140"/>
                    <geom name="l_femur" type="capsule" size="0.012" fromto="0 0 0 {-femur_len} 0 0" mass="{femur_m}" rgba="0.8 0.2 0.2 1"/>
                    {l_cable}

                    <body name="l_knee_joint" pos="{-femur_len} 0 0">
                        <joint name="l_knee" type="hinge" axis="0 1 0" range="-150 150"/>
                        {l_knee_hw}
                        <site name="l_foot" pos="0 0 {-tibia_len}" size="0.012" type="sphere" rgba="0 1 0 1"/>
                    </body>
                </body>
            </body>
        </worldbody>

        <actuator>
            <motor name="act_r_hip" joint="r_hip" gear="1"/>
            <motor name="act_r_knee" joint="r_knee" gear="1"/>
            <motor name="act_l_hip" joint="l_hip" gear="1"/>
            <motor name="act_l_knee" joint="l_knee" gear="1"/>
        </actuator>
    </mujoco>
    """
    return xml_str


def limit_motor_torque(tau_cmd, vel):
    # clamp torque to current limit (20A -> 12.5 Nm)
    tau = np.clip(tau_cmd, -peak_tau, peak_tau)

    # check voltage / back-emf limit when motor spins in same direction as torque
    # linear approximation from torque-speed curve in datasheet
    if tau > 0 and vel > 0:
        max_tau = bemf_slope * (omega_max - vel)
        if max_tau < 0:
            max_tau = 0.0
        if tau > max_tau:
            tau = max_tau
    elif tau < 0 and vel < 0:
        min_tau = -bemf_slope * (omega_max + vel)
        if min_tau > 0:
            min_tau = 0.0
        if tau < min_tau:
            tau = min_tau

    return tau


def plot_graphs(t_log, z_log, vz_log, tau_hip_log, tau_knee_log, vel_hip_log, vel_knee_log, pwr_hip_log, pwr_knee_log, pwr_tot_log):
    # create 4 subplots for height, torques, joint speeds and mechanical power
    cap_label = "Capstan ON (motors in torso)" if capstan_knee else "Capstan OFF (motors on knees)"
    fig, axs = plt.subplots(4, 1, figsize=(10, 10), sharex=True)
    fig.suptitle(f"Drop Test ({voltage}V, total = {total_mass} kg [chassis {chassis_mass:.2f} kg], {cap_label})", fontsize=11.5, fontweight="bold")

    # 1. Torso height Z and vertical speed
    axs[0].plot(t_log, z_log, color="black", linewidth=1.8, label="Torso height Z [m]")
    axs[0].axhline(0.04, color="red", linestyle="--", linewidth=1, label="Floor collision limit (0.04 m)")
    axs[0].set_ylabel("Height [m]")
    axs[0].grid(True, alpha=0.3)

    ax0_v = axs[0].twinx()
    ax0_v.plot(t_log, vz_log, color="gray", linestyle=":", alpha=0.7, label="Vertical speed Vz [m/s]")
    ax0_v.set_ylabel("Vz [m/s]", color="gray")

    lines0, labels0 = axs[0].get_legend_handles_labels()
    lines0_v, labels0_v = ax0_v.get_legend_handles_labels()
    axs[0].legend(lines0 + lines0_v, labels0 + labels0_v, loc="upper right", fontsize=8)

    # 2. Hip and Knee joint torques
    axs[1].plot(t_log, tau_hip_log, color="tab:red", linewidth=1.6, label="Hip torque [Nm]")
    axs[1].plot(t_log, tau_knee_log, color="tab:blue", linewidth=1.6, label="Knee torque [Nm]")
    axs[1].axhline(peak_tau, color="black", linestyle="--", linewidth=0.9, label=f"Peak limit (±{peak_tau} Nm)")
    axs[1].axhline(-peak_tau, color="black", linestyle="--", linewidth=0.9)
    axs[1].axhline(cont_tau, color="green", linestyle=":", linewidth=1.0, label=f"Continuous limit (±{cont_tau} Nm)")
    axs[1].axhline(-cont_tau, color="green", linestyle=":", linewidth=1.0)
    axs[1].set_ylabel("Torque [Nm]")
    axs[1].grid(True, alpha=0.3)
    axs[1].legend(loc="upper right", fontsize=8)

    # 3. Angular velocities (rad/s + rpm scale on right)

    axs[2].plot(t_log, vel_hip_log, color="tab:red", linewidth=1.6, label="Hip speed [rad/s]")
    axs[2].plot(t_log, vel_knee_log, color="tab:blue", linewidth=1.6, label="Knee speed [rad/s]")
    axs[2].axhline(omega_max_24, color="black", linestyle="-.", linewidth=0.9, label=f"No-load limit (±{omega_max_24:.1f} rad/s)")
    axs[2].axhline(-omega_max_24, color="black", linestyle="-.", linewidth=0.9)
    axs[2].axhline(omega_max_48, color="green", linestyle="-.", linewidth=0.9, label=f"No-load limit (±{omega_max_48:.1f} rad/s)")
    axs[2].axhline(-omega_max_48, color="green", linestyle="-.", linewidth=0.9)
    axs[2].set_ylabel("Speed [rad/s]")
    axs[2].grid(True, alpha=0.3)
    axs[2].legend(loc="upper right", fontsize=8)

    # secondary y-axis just to see RPM directly
    ax2_rpm = axs[2].twinx()
    y_min, y_max = axs[2].get_ylim()
    ax2_rpm.set_ylim(y_min * 9.549, y_max * 9.549)
    ax2_rpm.set_ylabel("Speed [RPM]")

    # 4. Mechanical power (P = |tau * omega|)
    axs[3].plot(t_log, pwr_tot_log, color="tab:purple", linewidth=1.8, label="Total power (all 4 motors) [W]")
    axs[3].plot(t_log, pwr_hip_log, color="tab:red", linestyle="--", linewidth=1.2, label="1x Hip power [W]")
    axs[3].plot(t_log, pwr_knee_log, color="tab:blue", linestyle="--", linewidth=1.2, label="1x Knee power [W]")
    axs[3].set_ylabel("Mech. Power [W]")
    axs[3].set_xlabel("Time [s]")
    axs[3].grid(True, alpha=0.3)
    axs[3].legend(loc="upper right", fontsize=8)

    plt.tight_layout()
    plt.show()


def main():
    # 1. Normal M-stance pose (knees up above torso, tibia vertical)
    stance_hip = -0.45
    stance_knee = 0.40

    # 2. Pre-landing extended pose (legs reach down for long braking stroke)
    pre_hip = 0.20
    pre_knee = -0.20

    sim_duration = 2.5

    xml = make_xml()
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)

    # set initial joint positions for mid-air drop
    data.qpos[1] = pre_hip       # r_hip
    data.qpos[2] = pre_knee      # r_knee
    data.qpos[3] = -pre_hip      # l_hip
    data.qpos[4] = -pre_knee     # l_knee

    # scale PD gains with total pair mass
    m_scale = total_mass / 1.0
    kp_stand = 45.0 * m_scale
    kd_stand = 2.2 * np.sqrt(m_scale)

    # soft spring + damper for catching a fall
    kp_absorb = 5.0 * m_scale
    kd_absorb = 0.5 * np.sqrt(m_scale)

    # helper flags for landing detection
    landed = False
    land_time = 0.0

    # lists for ploting graphs later
    t_log = []
    z_log = []
    vz_log = []
    tau_hip_log = []
    tau_knee_log = []
    vel_hip_log = []
    vel_knee_log = []
    pwr_hip_log = []
    pwr_knee_log = []
    pwr_tot_log = []

    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running() and data.time < sim_duration:
            t_start = time.time()

            # check if feet touched the ground yet
            if not landed and data.ncon > 0:
                landed = True
                land_time = data.time

            if not landed:
                # in mid-air: keep legs extended downward ready for impact
                target_hip = pre_hip
                target_knee = pre_knee
                kp = 5.0
                kd = 0.5
            else:
                # after touchdwon: smoothly transition from extended pose to M-stance while damping
                blend = min(1.0, (data.time - land_time) / 0.1)
                target_hip = pre_hip + (stance_hip - pre_hip)
                target_knee = pre_knee + (stance_knee - pre_knee)
                kp = kp_absorb + blend * (kp_stand - kp_absorb)
                kd = kd_absorb + blend * (kd_stand - kd_absorb)

            # PD controller for all 4 joints (left side has opposite signs)
            u_r_hip = kp * (target_hip - data.qpos[1]) - kd * data.qvel[1]
            u_r_knee = kp * (target_knee - data.qpos[2]) - kd * data.qvel[2]
            u_l_hip = kp * (-target_hip - data.qpos[3]) - kd * data.qvel[3]
            u_l_knee = kp * (-target_knee - data.qpos[4]) - kd * data.qvel[4]

            # apply motor limits before sending to mujoco
            data.ctrl[0] = limit_motor_torque(u_r_hip, data.qvel[1])
            data.ctrl[1] = limit_motor_torque(u_r_knee, data.qvel[2])
            data.ctrl[2] = limit_motor_torque(u_l_hip, data.qvel[3])
            data.ctrl[3] = limit_motor_torque(u_l_knee, data.qvel[4])

            mujoco.mj_step(model, data)

            # save data for graphs
            current_z = drop_h + data.qpos[0]
            p_hip = abs(data.ctrl[0] * data.qvel[1])
            p_knee = abs(data.ctrl[1] * data.qvel[2])
            p_tot = p_hip + p_knee + abs(data.ctrl[2] * data.qvel[3]) + abs(data.ctrl[3] * data.qvel[4])

            t_log.append(data.time)
            z_log.append(current_z)
            vz_log.append(data.qvel[0])
            tau_hip_log.append(data.ctrl[0])
            tau_knee_log.append(data.ctrl[1])
            vel_hip_log.append(data.qvel[1])
            vel_knee_log.append(data.qvel[2])
            pwr_hip_log.append(p_hip)
            pwr_knee_log.append(p_knee)
            pwr_tot_log.append(p_tot)

            viewer.sync()

            # keep simulation running roughly in real time
            sleep_t = model.opt.timestep - (time.time() - t_start)
            if sleep_t > 0:
                time.sleep(sleep_t)

    # print summary after closing viewer
    min_z = min(z_log)
    max_tau_hip = max(np.abs(tau_hip_log))
    max_tau_knee = max(np.abs(tau_knee_log))
    max_vel_hip = max(np.abs(vel_hip_log))
    max_vel_knee = max(np.abs(vel_knee_log))

    print(f"\n--- Simulation results (DROP TEST | Capstan = {capstan_knee}) ---")
    print(f"Setup: {voltage}V, total pair mass = {total_mass:.2f} kg (chassis = {chassis_mass:.2f} kg, 4 motors = {4*motor_mass:.2f} kg)")
    if min_z < 0.055:
        print(f"Lowest torso height: {min_z:.3f} m -> HIT THE FLOOR!")
    else:
        print(f"Lowest torso height: {min_z:.3f} m -> OK (absorbed)")
    print(f"Peak hip torque: {max_tau_hip:.2f} Nm | Peak knee torque: {max_tau_knee:.2f} Nm (limit: {peak_tau} Nm)")
    print(f"Peak hip speed: {max_vel_hip:.2f} rad/s ({max_vel_hip * 9.549:.0f} rpm)")
    print(f"Peak knee speed: {max_vel_knee:.2f} rad/s ({max_vel_knee * 9.549:.0f} rpm)")
    print(f"Peak total power: {max(pwr_tot_log):.1f} W")

    # always plot graphs after simulation ends
    plot_graphs(t_log, z_log, vz_log, tau_hip_log, tau_knee_log, vel_hip_log, vel_knee_log, pwr_hip_log, pwr_knee_log, pwr_tot_log)


if __name__ == "__main__":
    main()
