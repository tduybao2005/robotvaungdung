import numpy as np 
import math

l     = []
alpha = []
beta  = []
gamma = []

x_O1 = x_O2 = 0.098/2
x_O3 = x_O4 =-0.098/2
y_O1 = y_O4 = 0.1705/2
y_O2 = y_O3 =-0.1705/2

# l
l1 = math.sqrt(x_O1**2 + y_O1**2)
l2 = math.sqrt(x_O2**2 + y_O2**2)
l3 = math.sqrt(x_O3**2 + y_O3**2)
l4 = math.sqrt(x_O4**2 + y_O4**2)
l.extend([l1, l2, l3, l4])
for i in range(4):
    print(f"l{i+1} = {l[i]}")

# alpha 
alpha1 = np.arctan(y_O1 / x_O1)
alpha2 = np.arctan(y_O2 / x_O2) 
alpha3 = -np.pi + np.arctan(y_O3 / x_O3)
alpha4 = np.pi + np.arctan(y_O4 / x_O4)
alpha.extend([alpha1, alpha2, alpha3, alpha4])
for i in range(4):
    print(f"alpha{i+1} = {alpha[i] * 180 / math.pi}")

# beta 
beta1 = np.arctan(x_O1 / y_O1) 
beta2 = np.arctan(x_O2 / y_O2)
beta3 = np.arctan(x_O3 / y_O3) 
beta4 = np.arctan(x_O4 / y_O4)
beta.extend([beta1, beta2, beta3, beta4])
for i in range(4):
    print(f"beta{i+1} = {beta[i] * 180 / math.pi}")

# gamma
gamma1 =-np.pi/4
gamma2 = np.pi/4 
gamma3 =-np.pi/4
gamma4 = np.pi/4
# gamma1 = 0 
# gamma2 = 0 
# gamma3 = 0 
# gamma4 = 0

gamma.extend([gamma1, gamma2, gamma3, gamma4])
for i in range(4):
    print(f"gamma{i+1} = {gamma[i] * 180 / math.pi}")

# J1 
J1 = np.array([[np.sin(alpha[i] + beta[i] + gamma[i]),
                -np.cos(alpha[i] + beta[i] + gamma[i]),
                -l[i] * np.cos(beta[i] + gamma[i])] for i in range(4)])
print(f"J1 = {J1}")

# R_theta
theta = 0
R_theta = np.array([[np.cos(theta), np.sin(theta), 0],
                    [-np.sin(theta), np.cos(theta), 0],
                    [0, 0, 1]])
print(f"R_theta = {R_theta}")

# J2
r = 0.024
J2 = [[r * np.cos(gamma[i]) for i in range(4)]] * np.eye(4)
print(f"J2 = {J2}")

# phi_d
phi_d = [[40], [40], [-40], [-40]]

# Vi
Vi = R_theta.T @ np.linalg.pinv(J1) @ J2 @ phi_d 
print(f"Vi = {Vi}")

#Vr 
Vr = R_theta @ Vi 
print(f"Vr = {Vr}")

