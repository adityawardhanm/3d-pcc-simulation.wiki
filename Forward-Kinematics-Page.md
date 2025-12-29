# Forward Kinematics

This is the mathematical theory which was used to design and deploy the physics pipeline for a 4-channel pneumatic soft robot simulator, which can be used in 3D.

This pipeline delivers both the positional vector for the end effector and a homogeneous transformation matrix.


## Common Parameters

- **Channel Geometry**: Channel Radius $r_c$ (in mm), Septum thickness $t_s$ (in mm)
- **Actuation Pressures**: (uniform across all segments) Channel $\{A, B, C, D\}$ pressure (in kPa)
- **Manufacturing Pre-Strain**: (We assume uniform axial pre-strain) Axial pre-strain $\epsilon_{\text{pre}}$
- **Individual Parameters**:
  - Length $L_i$ (in mm)
  - Outer Radius $R_i$ (in mm)
  - Wall Thickness $t_{w,i}$ (in mm)
- **Material & Intrinsic Properties**: Name, Youngs Modulus $K$
- **Mathematical Properties**: Neo-Hookean (requires $\mu$), Mooney-Rivlin (requires $C_1$ and $C_2$), Ogden Model (1-Term) (requires $\mu_1$, $\alpha_1$)

**Note**: For different models, $\mu$ (Initial Shear Modulus, in MPa) is defined differently:

- For **Neo-Hookean**:

$$\mu = \mu_{\text{Neo-Hookean}}$$

- For **Mooney-Rivlin**:

$$\mu = 2(C_1 + C_2)$$

- For **Ogden (1-term)**:

$$\mu = \frac{\mu_1 \alpha_1}{2}$$


## Model Assumptions

This model relies on several key assumptions:

1. **Incompressible hyperelastic material**: Poisson's ratio $\nu \approx 0.5$
2. **Thin-walled cylindrical geometry**: The ratio of wall thickness to radius $t_w/R < 0.2$
3. **No viscoelastic effects**: The robot's response to pressure is instantaneous
4. **No self-collision**: The robot does not intersect with itself during bending
5. **Piecewise Constant Curvature (PCC)**: Each segment bends into a perfect circular arc

## Step 1: Material Constitutive Model

**AIM**: To find Tangent Modulus at Pre-Strain

**REQUIRED**: Initial Shear Modulus, stretch ratio $\lambda = 1 + \epsilon$, Material constants ($\mu$ for Neo-Hookean; $C_1$ and $C_2$ for Mooney-Rivlin; $\mu_1$ and $\alpha_1$ for Ogden 1-term)

**METHOD**:

For different models, $E_{\tan}$ (Tangent Modulus) is calculated as:

- For **Neo-Hookean**:

$$E_{\tan}(\epsilon) = \mu \left[ 2(1+\epsilon) + (1+\epsilon)^{-2} \right]$$

- For **Mooney-Rivlin**:

$$E_{\tan}(\epsilon) = 2 \left[ (-C_2 \lambda^{-2})(\lambda^2 - \lambda^{-1}) + (C_1 + C_2 \lambda^{-1})(2\lambda + \lambda^{-2}) \right]$$

- For **Ogden (1-term)**:

$$E_{\tan}(\epsilon) = \mu_1 \left[ \alpha_1 \lambda^{\alpha_1 - 1} + \frac{\alpha_1}{2} \lambda^{-\alpha_1/2 - 1} \right]$$

### Validation Check

**AIM**: To check whether the material is perfectly incompressible

**REQUIRED**: Initial Shear Modulus $\mu$ and Bulk Modulus $K$

**METHOD**:

1. Find approximate modulus:

$$E_{\text{approx}} = 3\mu$$

2. Find full relation:

$$E_{\text{full}} = \frac{9K\mu}{3K + \mu}$$

3. Calculate percent difference:

$$\text{Percent Difference} = \left| \frac{E_{\text{approx}} - E_{\text{full}}}{E_{\text{full}}} \right| \times 100\%$$

The percent difference should be less than 2% for a valid incompressibility assumption.


## Step 2.1: Structural Rigidity Model

**AIM**: To find Second Moment of Area ($I$) and use the Tangent Modulus ($E$) to find Flexural Rigidity ($EI$)

**REQUIRED**: For each segment: Outer Radius $R_i$, Wall Thickness $t_{w,i}$, and $E_{\tan}$ (from Step 1)

**METHOD**:

1. Find inner radius for each segment:

$$r_i = R_i - t_{w,i}$$

2. Find second moment of area for each segment:

$$I_i = \frac{\pi}{4}(R_i^4 - r_i^4)$$

3. Find flexural rigidity for each segment:

$$(EI)_i = E_{\tan} \cdot I_i$$

*Note: This occurs in parallel with the Actuation Model (Step 2.2)*

## Step 2.2: Actuation Model

**AIM**: Find the Resultant Moment and Bending Plane Angle

**REQUIRED**: Channel radius $r_c$, septum thickness $t_s$, and pressures from channels $\{A, B, C, D\}$

**METHOD**:

1. Find channel area:

$$A_c = \frac{\pi r_c^2}{4}$$

2. Find centroid distance:

$$y_c = \left( r_c + \frac{t_s}{2} \right) + \frac{4 r_c}{3\pi}$$

3. Find directional moment for the A and C channels:

$$M_{ac} = \Delta p_{ac} \cdot A_c \cdot y_c$$ 

where $\Delta p_{ac} = p_A - p_C$

4. Find directional moment for the B and D channels:

$$M_{bd} = \Delta p_{bd} \cdot A_c \cdot y_c$$ 

where $\Delta p_{bd} = p_B - p_D$

5. Find resultant moment:

$$M_{\text{res}} = \sqrt{M_{ac}^2 + M_{bd}^2}$$

6. Find bending plane angle:

$$\phi = \textrm{atan2}(M_{bd}, M_{ac})$$

*Note: This occurs in parallel with the Structural Rigidity Model (Step 2.1)*

## Step 3: Curvature Model

**AIM**: Find Curvature ($\kappa_i$)

**REQUIRED**: Resultant Moment ($M_{\text{res}}$) and Flexural Rigidity ($(EI)_i$)

**METHOD**:

1. Find curvature for each segment:

$$\kappa_i = \frac{M_{\text{res}}}{(EI)_i}$$

2. Also find radius of curvature for validation:

$$\rho_i = \frac{1}{\kappa_i}$$

## Step 4: PCC Kinematic Model

**AIM**: Find Segment Arc Angles and Transformation Matrices

**REQUIRED**: Segment Length $L_i$, Axial Pre-Strain $\epsilon_{\text{pre}}$, Curvature $\kappa_i$, and Bending Plane Angle $\phi$

**METHOD**:

1. Find pre-strained length for each segment:

$$L_{\text{pre},i} = L_i \cdot (1 + \epsilon_{\text{pre}})$$

2. Find arc angle for each segment:

$$\theta_i = \kappa_i \cdot L_{\text{pre},i}$$

3. Find the homogeneous transformation matrix for each segment:

$$T_i = \begin{pmatrix} \cos^2\phi + \sin^2\phi \cos\theta & -\sin\phi \cos\phi (1-\cos\theta) & \cos\phi \sin\theta & \frac{\cos\phi (1-\cos\theta)}{\kappa} \\ 
-\sin\phi \cos\phi (1-\cos\theta) & \sin^2\phi + \cos^2\phi \cos\theta & \sin\phi \sin\theta & \frac{\sin\phi (1-\cos\theta)}{\kappa} \\ 
-\cos\phi \sin\theta & -\sin\phi \sin\theta & \cos\theta & \frac{\sin\theta}{\kappa} \\ 
0 & 0 & 0 & 1 \end{pmatrix}$$