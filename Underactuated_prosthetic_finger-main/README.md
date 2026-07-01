# Underactuated Tendon-Driven Finger Simulation

This repository contains a quasi-static MATLAB simulation of a tendon-driven, 2-joint underactuated robotic finger. The script sweeps the tendon force from 0 to 40 N and calculates the joint angles, moment arms, and normal contact force as the finger transitions from free space to contacting a rigid horizontal surface.

---

## 📌 Table of Contents
1. Introduction  
2. Phase 1: Free Motion  
3. Phase 2: Post-Contact  
   3.1 Stable Force Build-Up  
   3.2 Singularity Limit  
   3.3 Post-Singularity Phase
4. Simulation Results

  

---

## 1️⃣ Introduction

This project models a tendon-driven robotic finger with:
- Two revolute joints (**θ₁, θ₂**)  
- A single tendon force (**F**)  
- Linear rotational springs  
- A rigid, frictionless contact surface  

### Key Parameters

| Symbol | Description |
|------|-------------|
| F | Tendon force (0–40 N) |
| N | Normal reaction force |
| r₁, r₂ | Moment arms |
| L₁, L₂ | Link lengths |
| k₁, k₂ | Spring stiffness |
| d₁, d₂ |horizontal Moment arms |

---

## 2️⃣ Phase 1: Free Motion 
Before contact:
- No external forces  
- Only tendon and spring torques act  

### Equilibrium Equations

θ₁ = (F · r₁) / k₁  
θ₂ = (F · r₂) / k₂  

The finger makes contact when the vertical position of the fingertip(Y_contact = -0.060 m).

From standard forward kinematics, the Y-position of the tip is:

  Y_tip = -(L1 * sin(θ₁) + L2 * sin(θ₁ + θ₂))

To find the exact force required to reach the table, we substitute the free-motion equilibrium equations into the kinematic constraint:

  0.060 = L1 * sin((F * r1) / k1) + L2 * sin((F * r1) / k1 + (F * r2) / k2)

Plugging in our system parameters (L1 = 0.050, L2 = 0.040, k1 = 0.5, 
k2 = 0.3, r1 = 0.015, r2 = 0.010), we get a non-linear equation purely in 
terms of F:

  0.060 = 0.050 · sin(0.03 · F) + 0.040 · sin(0.0633 · F)

Solving this equation yields F ≈ 17.17 N. This perfectly matches the simulation output, marking the exact threshold where Phase 1 (Free Motion) ends and Phase 2 (Contact) begins.

## 3️⃣ Phase 2: Post-Contact

Once the fingertip reaches the surface at $Y = -60$ mm, a vertical normal force ($N$) is exerted by the table. As the tendon force ($F$) continues to increase to 40 N, the finger goes through three distinct mechanical stages:

---

### 3.1 Stable Force Build-Up (17.2 N → 34.8 N)

The finger must find a new equilibrium where the normal force balances the tendon torques at both joints. The simulation solves for the angles using this master residual equation, where $d_1$ and $d_2$ are the horizontal moment arms:

- **Master Residual:**

$$( F \cdot r_1 - k_1\theta_1 ) \cdot d_2 = ( F \cdot r_2 - k_2\theta_2 ) \cdot d_1$$

- **Normal Force:**

$$N = \frac{F \cdot r_1 - k_1\theta_1}{d_1}$$

---

### 3.2 The Singularity Limit (≈ 34.8 N)

As the finger curls, the knuckle of Joint 2 moves closer to being directly above the fingertip, causing its horizontal moment arm ($d_2$) to shrink. At exactly 34.8 N, the distal link points perfectly straight down.

Liftoff happens at the exact point of "maximum reach." The finger can reach deepest when the distal link (Link 2) is pointing straight down.
 
- If it points straight down, its global angle is exactly 90 degrees: $\theta_1 + \theta_2 = 90^\circ$ (or $\pi/2$ radians).
- Because it is pointing straight down, Link 2 contributes its full length ($40$ mm) to the downward reach.
- Since the table is at $60$ mm deep, Link 1 must bridge the remaining $20$ mm gap.
 
We can use this to find the exact base angle ($\theta_1$):
 
$$L_1 \sin(\theta_1) = 20 \text{ mm}$$
 
$$50 \sin(\theta_1) = 20$$
 
$$\sin(\theta_1) = 0.4$$
 
$$\theta_1 = 23.58^\circ \text{ (or } 0.4115 \text{ rad)}$$
 
Now we easily find $\theta_2$:
 
$$\theta_2 = 90^\circ - 23.58^\circ$$
 
$$\theta_2 = 66.42^\circ \text{ (or } 1.1593 \text{ rad)}$$
 
---
 
### - Finding the Tendon Force ($F$) at Liftoff
 
Because the distal link is pointing straight down ($\theta_1 + \theta_2 = 90^\circ$), its horizontal moment arm is zero:
 
$$d_2 = L_2 \cos(90^\circ) = 0$$
 
If $d_2 = 0$, it means the table's normal force passes straight through the middle joint and creates zero torque. At this precise millisecond, Joint 2 is fighting the tendon completely by itself using only its spring.
 
We can plug this into Joint 2's equilibrium equation:
 
$$F \cdot r_2 = k_2\theta_2 + N(0)$$
 
$$F(0.010) = 0.3(1.1593)$$
 
$$F = 34.78 \text{ N}$$
### 3.3 Post-Singularity Phase (34.8 N to 40 N)

At 34.8 N, the distal link hits 90° and the moment arm $d_2$ becomes zero. Beyond this point, the stable quasi-static equations "break" because:

1. **Loss of Equilibrium:** To stay on the table at 34.8 N, the math would require the table to pull the finger down (negative Normal force), which is physically impossible.

2. **The "Snap" Effect:** Since the table can no longer provide a resisting torque ($N \cdot d_2 = 0$), the tendon torque instantly overpowers the spring. In a massless model, this results in an infinite acceleration where the link "snaps" from 90° to its mechanical limit in zero time.

Therefore, the flatline after 34.8 N represents the theoretical limit of our predictable, stable static model before unmodeled dynamic collapse takes over.

## 4️⃣ Simulation Results: 


![Graph 1](graph_1.png)


The plot illustrates three distinct mechanical phases as the tendon force ($F$) sweeps from 0 to 40 N:
1. **Phase 1: Free Motion (0 N $\rightarrow$ 17.2 N)**: Both proximal ($\theta_1$) and distal ($\theta_2$) angles increase linearly and the tendon torque is balanced solely by the internal torsional springs ($k_1, k_2$).
2.  **Phase 2: Stable Sliding & Reconfiguration (17.2 N $\rightarrow$ 34.8 N)**: Upon contact with the surface, the finger must reconfigure to maintain equilibrium. The proximal joint ($\theta_1$) begins to decrease (straighten) as the normal force $N$ from the table provides a counter-torque. Because of the large moment arm ($d_1$), this force effectively "straightens" the base joint, sliding the finger backward while the distal joint ($\theta_2$) curls more aggressively. This "sliding" behavior allows the finger to build up normal force ($N$) while staying pinned to the table.
3.   **Phase 3: Singularity & Kinematic Lock ($34.8\text{ N} \rightarrow 40\text{ N}$)**: The resulting flatline represents the Kinematic Lock, where the geometry remains fixed because the mechanism has reached its physical limit.

![Graph 2](graph_2.png)

This plot shows the finger's physical shape at four key tendon force values, with the yellow horizontal line representing the flat contact surface (y = 0, which is 60 mm below J1).

1. **F = 0 N (white):** Finger is fully extended and horizontal — both joints at rest with no tendon pull. Springs hold the finger straight.
2. **F = 17.2 N (cyan):** First contact configuration. Both joints have flexed enough that the fingertip just reaches the surface. This is the transition point between free motion and constrained motion.
3. **F = 34.8 N (green):** Singularity configuration. The proximal link (J1) has rotated slightly back toward extension while the distal link (J2) has curled significantly further — reaching the geometric limit where the total finger angle φ = θ₁ + θ₂ = 90°. The distal link is nearly vertical and d₂ approaches zero, meaning the contact force N can no longer create any torque at J2.
4. **F = 40 N (red dashed):** Finger is frozen at the singularity configuration. No further joint motion beyond this point. 

