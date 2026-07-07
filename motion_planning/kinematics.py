import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation

# ── ROBOT ARM PARAMETERS ──
L1 = 2.0  # length of link 1
L2 = 1.5  # length of link 2

def forward_kinematics(theta1, theta2):
    """Given joint angles, find end effector position"""
    x1 = L1 * np.cos(theta1)
    y1 = L1 * np.sin(theta1)
    
    x2 = x1 + L2 * np.cos(theta1 + theta2)
    y2 = y1 + L2 * np.sin(theta1 + theta2)
    
    return (x1, y1), (x2, y2)  # joint position, end effector position

def inverse_kinematics(x, y, elbow_up=True):
    """Given target position, find joint angles"""
    # Distance from origin to target
    r = np.sqrt(x**2 + y**2)
    
    # Check if target is reachable
    if r > (L1 + L2):
        return None  # too far
    if r < abs(L1 - L2):
        return None  # too close
    
    # Law of cosines for theta2
    cos_theta2 = (x**2 + y**2 - L1**2 - L2**2) / (2 * L1 * L2)
    cos_theta2 = np.clip(cos_theta2, -1, 1)  # numerical safety
    
    if elbow_up:
        theta2 = np.arccos(cos_theta2)
    else:
        theta2 = -np.arccos(cos_theta2)
    
    # theta1 calculation
    theta1 = np.arctan2(y, x) - np.arctan2(
        L2 * np.sin(theta2), 
        L1 + L2 * np.cos(theta2)
    )
    
    return theta1, theta2


def visualize_fk():
    """Show forward kinematics for several joint angle combinations"""
    fig, axes = plt.subplots(1, 3, figsize=(15, 5))
    
    test_angles = [
        (np.radians(30), np.radians(45)),
        (np.radians(90), np.radians(-60)),
        (np.radians(0), np.radians(90)),
    ]
    
    for i, (theta1, theta2) in enumerate(test_angles):
        joint, end_effector = forward_kinematics(theta1, theta2)
        
        ax = axes[i]
        # Draw link 1
        ax.plot([0, joint[0]], [0, joint[1]], 'b-', linewidth=4, label='Link 1')
        # Draw link 2
        ax.plot([joint[0], end_effector[0]], [joint[1], end_effector[1]], 
                'g-', linewidth=4, label='Link 2')
        
        # Draw joints
        ax.plot(0, 0, 'ko', markersize=12, label='Base')
        ax.plot(joint[0], joint[1], 'ro', markersize=10, label='Elbow')
        ax.plot(end_effector[0], end_effector[1], 'r*', markersize=20, label='End Effector')
        
        ax.set_xlim(-4, 4)
        ax.set_ylim(-4, 4)
        ax.set_aspect('equal')
        ax.grid(True, alpha=0.3)
        ax.set_title(f'θ1={np.degrees(theta1):.0f}°, θ2={np.degrees(theta2):.0f}°\n'
                     f'End Effector: ({end_effector[0]:.2f}, {end_effector[1]:.2f})')
        ax.legend(fontsize=8)
    
    plt.suptitle('Forward Kinematics — Joint Angles → Position', fontsize=14, fontweight='bold')
    plt.tight_layout()
    plt.savefig('forward_kinematics.png', dpi=150, bbox_inches='tight')
    plt.show()


def visualize_ik():
    """Show inverse kinematics for several target positions"""
    fig, axes = plt.subplots(1, 3, figsize=(15, 5))
    
    targets = [(2.5, 1.5), (1.0, 3.0), (-2.0, 1.0)]
    
    for i, (tx, ty) in enumerate(targets):
        result = inverse_kinematics(tx, ty, elbow_up=True)
        
        ax = axes[i]
        
        if result is None:
            ax.text(0.5, 0.5, 'Target unreachable!', ha='center', 
                    transform=ax.transAxes, fontsize=14, color='red')
            ax.set_title(f'Target ({tx}, {ty}) — UNREACHABLE')
        else:
            theta1, theta2 = result
            joint, end_effector = forward_kinematics(theta1, theta2)
            
            # Draw links
            ax.plot([0, joint[0]], [0, joint[1]], 'b-', linewidth=4, label='Link 1')
            ax.plot([joint[0], end_effector[0]], [joint[1], end_effector[1]], 
                    'g-', linewidth=4, label='Link 2')
            
            # Draw joints
            ax.plot(0, 0, 'ko', markersize=12, label='Base')
            ax.plot(joint[0], joint[1], 'ro', markersize=10, label='Elbow')
            
            # Draw target vs achieved
            ax.plot(tx, ty, 'x', color='purple', markersize=15, 
                    markeredgewidth=3, label='Target')
            ax.plot(end_effector[0], end_effector[1], 'r*', markersize=20, 
                    label='Achieved')
            
            ax.set_title(f'Target: ({tx}, {ty})\n'
                        f'θ1={np.degrees(theta1):.1f}°, θ2={np.degrees(theta2):.1f}°')
        
        ax.set_xlim(-4, 4)
        ax.set_ylim(-4, 4)
        ax.set_aspect('equal')
        ax.grid(True, alpha=0.3)
        ax.legend(fontsize=8)
    
    plt.suptitle('Inverse Kinematics — Target Position → Joint Angles', 
                 fontsize=14, fontweight='bold')
    plt.tight_layout()
    plt.savefig('inverse_kinematics.png', dpi=150, bbox_inches='tight')
    plt.show()


def animate_reaching_motion():
    """Animate arm smoothly moving to reach a target"""
    fig, ax = plt.subplots(figsize=(7, 7))
    ax.set_xlim(-4, 4)
    ax.set_ylim(-4, 4)
    ax.set_aspect('equal')
    ax.grid(True, alpha=0.3)
    ax.set_title('Robot Arm — Inverse Kinematics Animation')
    
    line1, = ax.plot([], [], 'b-', linewidth=4)
    line2, = ax.plot([], [], 'g-', linewidth=4)
    joint_dot, = ax.plot([], [], 'ro', markersize=10)
    end_dot, = ax.plot([], [], 'r*', markersize=20)
    target_dot, = ax.plot([2.5, 2.5], [2.0, 2.0], 'x', color='purple', 
                          markersize=15, markeredgewidth=3)
    
    target_x, target_y = 2.5, 2.0
    target_theta1, target_theta2 = inverse_kinematics(target_x, target_y)
    
    start_theta1, start_theta2 = 0, 0
    n_frames = 50
    
    def update(frame):
        t = frame / n_frames
        theta1 = start_theta1 + t * (target_theta1 - start_theta1)
        theta2 = start_theta2 + t * (target_theta2 - start_theta2)
        
        joint, end_effector = forward_kinematics(theta1, theta2)
        
        line1.set_data([0, joint[0]], [0, joint[1]])
        line2.set_data([joint[0], end_effector[0]], [joint[1], end_effector[1]])
        joint_dot.set_data([joint[0]], [joint[1]])
        end_dot.set_data([end_effector[0]], [end_effector[1]])
        
        return line1, line2, joint_dot, end_dot
    
    ani = animation.FuncAnimation(fig, update, frames=n_frames, 
                                   interval=50, blit=True, repeat=True)
    plt.savefig('arm_reaching_final.png', dpi=150, bbox_inches='tight')
    plt.show()


if __name__ == '__main__':
    print("=== Forward Kinematics ===")
    visualize_fk()
    
    print("\n=== Inverse Kinematics ===")
    visualize_ik()
    
    print("\n=== Animated Reaching Motion ===")
    animate_reaching_motion()
