# 墙面二维 IMU 与轮速 ESKF

墙切平面上的名义状态是位置 \((x, y)\)、航向 \(\theta\) 和墙面速度 \((v_x, v_y)\)。误差状态 10 维，从定位 v2 的 20 维收下来。名义轨迹每个 IMU 步积分；左右轮速、侧向非完整约束和重力航向是观测。加计零偏、顶轴陀螺零偏和左右轮速标度在名义里保持，只靠误差状态随机游走。

\((x, y)\) 相对墙面原点，单位是米。\(\theta\) 是车头相对墙面 \(+\mathrm{X}\) 的角度，从墙外看顺时针为正。实现在 `include/wall_fusion.h` 与 `src/wall_fusion.c`。

配置里的前后杆臂不进这一拍。轮系仍是左右差速，不是前后轴差速。

---

## 1. 名义状态

| 量 | 含义 |
|---|---|
| \(x, y\) | 墙切平面位置，米 |
| \(\theta\) | 车头相对 \(+\mathrm{X}\)，弧度，朝 \(+\mathrm{Y}\) 为正 |
| \(v_x, v_y\) | 同一坐标里的速度 |
| \(b_{a,右}, b_{a,前}\) | 墙内加计零偏 |
| \(b_{g,顶}\) | 墙外法向陀螺零偏 |
| \(s_L, s_R\) | 左右轮速标度 |

本拍派生、不单独积分：

| 量 | 含义 |
|---|---|
| \(v\) | 车体前向速度 |
| \(v_{右}\) | 侧向非完整约束更新之后的车体右向速度 |
| \(\omega\) | 本拍用于名义的绕顶角速度，左转正 |
| \(\Delta\theta_{陀螺} - \Delta\theta_{轮}\) | 只供观察，不改正航向 |

拍与拍之间还记住上一拍左右转子计数和墙内比力低通。低通只服务重力观测。

---

## 2. 20 维收到 10 维

定位 v2 的误差状态在 `naiad_algodash_localization_v2/man/ins-hull-rel.md` 第 4 节，代码是 `src/hull/hull_ekf.cpp` 的 `kN = 20`：姿态 3、船体系速度 3、船体系位置 3、加计零偏 3、陀螺零偏 3、五路轮速标度 5。墙面没有船体、ECEF 和地球自转，对应它的模式 A（\(\omega_{is}^s = 0\)）。

| 原状态 | 维 | 墙面留下 | 维 | 去掉的原因 |
|---|---|---|---|---|
| 姿态误差 | 3 | \(\delta\theta\) | 1 | 横滚、俯仰由墙面约束，不估计 |
| 速度误差 | 3 | \(\delta v_x, \delta v_y\) | 2 | 没有墙法向速度，也不做法向 NHC |
| 位置误差 | 3 | \(\delta x, \delta y\) | 2 | 没有法向位置 |
| 加计零偏 | 3 | \(\delta b_{a,右}, \delta b_{a,前}\) | 2 | 法向加计不积分 |
| 陀螺零偏 | 3 | \(\delta b_{g,顶}\) | 1 | 只有这根轴改变 \(\theta\) |
| 轮速标度 | 5 | \(\delta s_L, \delta s_R\) | 2 | 没有前轮和两只小轮 |

共 10 维，顺序仍是姿态、速度、位置、加计零偏、陀螺零偏、标度：

\[
x=
\begin{bmatrix}
\delta\theta & \delta v_x & \delta v_y & \delta x & \delta y &
\delta b_{a,右} & \delta b_{a,前} & \delta b_{g,顶} & \delta s_L & \delta s_R
\end{bmatrix}^{\mathrm T}
\]

再去掉速度，轮速标度就没有捷联速度可以对照。再把左右标度合成一个，就不能各做一条前向观测。所以停在 10 维。

v2 里轮速观测的航向列是 0，左右轮差不改航向。这里同样：轮速 \(H\) 的 \(\delta\theta\) 列为 0。侧向 NHC 也只改正墙面速度，不改正 \(\theta\)。航向来自顶轴陀螺的名义积分，再加上重力观测。

---

## 3. 坐标系

轴以 `device_xcar` 的 `docs/axis.md` 和 `wall_odom.c` 为准。IMU 按标签装正：原始 \(+\mathrm{X}\) 车右、\(+\mathrm{Y}\) 车头、\(+\mathrm{Z}\) 车顶。`imuFrdToRfu` 给出快照 \((+\mathrm{rawX}, -\mathrm{rawZ}, +\mathrm{rawY})\)，即车右、车底、车头。融合读这份快照，不要把 `ahrs_yaw_rel_deg` 当作墙面 \(\theta\)。

### 3.1 车辆轴

快照原样是车右、车底、车头。墙内用车右和车头，航向绕车底。映射后第三轴存 \(-\omega_{车底}\)，后面的 \(\dot\theta=-\omega_{航向轴}\) 才等于 \(+\omega_{车底}\)。

| 车辆轴 | 快照下标 | 符号 |
|---|---|---|
| 右（墙内） | 0 | \(+1\) |
| 前，车头（墙内） | 2 | \(+1\) |
| 航向轴，\(-\)车底 | 1 | \(-1\) |

\[
a_{右} = +a_{快照}[0],\quad
a_{前} = +a_{快照}[2],\quad
\omega_{航向轴} = -\omega_{快照}[1]
\]

陀螺同一张表。右 \(\times\) 车底 \(=\) 车头。

### 3.2 墙切平面

与固件上报相同。\(\theta\) 从车头朝上量起，从墙外看顺时针为正。朝上为 \(0\)，朝右为 \(+\pi/2\)，朝下为 \(\pi\)，朝左为 \(-\pi/2\)。

- \(+\mathrm{X}\)：写入 `wall_x_m`。\(\theta=0\) 前进时增加
- \(+\mathrm{Y}\)：内部积分轴。画面和 `wall_y_m` 用 \(-\mathrm{Y}\)

车头朝上（\(\theta=0\)）时，前向单位向量是 \((1, 0)\)，右向是 \((0, 1)\)。一般航向：

\[
\begin{bmatrix} v_x \\ v_y \end{bmatrix}
=
\begin{bmatrix} \cos\theta & -\sin\theta \\ \sin\theta & \cos\theta \end{bmatrix}
\begin{bmatrix} v_{前} \\ v_{右} \end{bmatrix}
\]

反过来，\(v_{前}=v_x\cos\theta+v_y\sin\theta\)，\(v_{右}=-v_x\sin\theta+v_y\cos\theta\)。

\[
\theta=\operatorname{atan2}(-a_{右}, a_{前})
\]

| 车头 | 比力 | \(\theta\) |
|---|---|---|
| 朝上 | \(a_{前}=+g\) | \(0\) |
| 朝右 | \(a_{右}=-g\) | \(+\pi/2\) |
| 朝下 | \(a_{前}=-g\) | \(\pi\) |
| 朝左 | \(a_{右}=+g\) | \(-\pi/2\) |

### 3.3 转角符号

\(\omega_{车底}\) 朝墙里为正，从墙外看是顺时针，\(\theta\) 增加。

\[
\dot\theta = +\omega_{车底} = -(\omega_{航向轴}-b_g)
\]

名义增量相对航向轴零偏带了负号，误差定义成真值减名义时：

\[
\delta\dot\theta = +\delta b_g
\]

### 3.4 车体中心

滤波名义位置是 IMU 原点。配置 `lever_imu_to_car_body_m_right`、`lever_imu_to_car_body_m_front`、`lever_imu_to_car_body_m_up` 是从 IMU 指向车体中心的杆臂，轴序为车右、车头、车顶。右、前随 \(\theta\) 转到墙切平面，车顶沿墙外法向，不进画面。

\[
\begin{bmatrix} x_{中心} \\ y_{中心} \end{bmatrix}
=
\begin{bmatrix} x \\ y \end{bmatrix}
+
\begin{bmatrix} \cos\theta & -\sin\theta \\ \sin\theta & \cos\theta \end{bmatrix}
\begin{bmatrix} \ell_{前} \\ \ell_{右} \end{bmatrix}
\]

网页红线的水平位置是 \(x_{中心}\)（固件 `wall_x_m`），垂直位置是 \(-y_{中心}\)（固件 `wall_y_m`）。

### 3.5 初始对准

积分开始前先对准，不从 \(\theta=0\) 起画车体中心。航向用第 3.2 节的 \(\theta=\operatorname{atan2}(-a_{右}, a_{前})\)。墙内比力模长落在 \(0.7g\) 到 \(1.3g\) 才锁定；没锁定就继续等下一帧，不积分、不画点。

锁定后车体中心的初值是墙面原点。IMU 位置用配置里 IMU 到车体中心的杆臂反算，右、前随这个航向转到墙切平面，车顶仍不进 \(x,y\)：

\[
\begin{bmatrix} x \\ y \end{bmatrix}
=
-
\begin{bmatrix} \cos\theta & -\sin\theta \\ \sin\theta & \cos\theta \end{bmatrix}
\begin{bmatrix} \ell_{前} \\ \ell_{右} \end{bmatrix}
\]

对准只写这一组初值，并把航向方差改成重力观测的 \((0.02\,\mathrm{rad})^2\)。之后 `wallFusionStep` 仍积分 IMU 原点，画红线时再按第 3.4 节补回车体中心。前后轮杆臂不参与对准。

---

## 4. 名义预测

每个 IMU 步先减已估计零偏。地球自转丢掉。\(\Delta t\) 取相邻两帧 `update_us` 的差，单位秒。和轮速对齐、网页时间轴仍用 `local_us`，它和 `mono_ms` 是同一套钟。

比力转到墙面坐标，再补重力。\(\theta=0\) 时 \(+\mathrm{X}\) 朝上，静止比力沿 \(+\mathrm{X}\)，重力加速度是 \((-g, 0)\)，\(g=9.80665\,\mathrm{m/s^2}\)。

\[
\begin{aligned}
a_x &= f_{前}\cos\theta_{mid}-f_{右}\sin\theta_{mid}-g\\
a_y &= f_{前}\sin\theta_{mid}+f_{右}\cos\theta_{mid}
\end{aligned}
\]

\(\theta_{mid}\) 是本拍起点和终点航向的中点。然后

\[
v \leftarrow v+a\,\Delta t,\qquad
p \leftarrow p+v_{mid}\,\Delta t,\qquad
\theta \leftarrow \mathrm{wrap}(\theta+\Delta\theta)
\]

IMU 有效时 \(\Delta\theta=-(\omega_{航向轴}-b_g)\Delta t=+(\omega_{车底}-b_{g,车底})\Delta t\)。IMU 无效时名义航向改用轮差

\[
\Delta\theta_{轮}=\frac{\Delta s_L-\Delta s_R}{L}
\]

这一拍不再减比力，速度保持，位置仍用当前速度积分。

### 4.1 状态方程

误差状态按真值减名义。连续方程是 \(\dot x=Fx+w\)。零偏和标度的确定性部分为 0，只留过程噪声：

\[
\begin{aligned}
\delta\dot\theta &= \delta b_{g,顶}\\
\delta\dot v_x &= -f_{墙,y}\,\delta\theta+\sin\theta\,\delta b_{a,右}-\cos\theta\,\delta b_{a,前}\\
\delta\dot v_y &= f_{墙,x}\,\delta\theta-\cos\theta\,\delta b_{a,右}-\sin\theta\,\delta b_{a,前}\\
\delta\dot x &= \delta v_x\\
\delta\dot y &= \delta v_y\\
\delta\dot b_{a,右}&=0,\qquad
\delta\dot b_{a,前}=0,\qquad
\delta\dot b_{g,顶}=0\\
\delta\dot s_L&=0,\qquad
\delta\dot s_R=0
\end{aligned}
\]

对应的 \(F\) 只有这些非零元：\(F_{\theta,b_g}=1\)，\(F_{v_x,\theta}=-f_{墙,y}\)，\(F_{v_y,\theta}=f_{墙,x}\)，\(F_{v_x,b_{a,右}}=\sin\theta\)，\(F_{v_x,b_{a,前}}=-\cos\theta\)，\(F_{v_y,b_{a,右}}=-\cos\theta\)，\(F_{v_y,b_{a,前}}=-\sin\theta\)，\(F_{x,v_x}=1\)，\(F_{y,v_y}=1\)。

离散传播

\[
\Phi\approx I+F\Delta t,\qquad P\leftarrow\Phi P\Phi^{\mathrm T}+Q
\]

\(Q\) 是对角阵。\(f_{墙}\) 是还没加重力的墙面比力。IMU 无效时，比力项和 \(\delta b_g\) 对 \(\delta\theta\) 的耦合去掉，航向过程噪声改用轮差角速度噪声。

\(f_{墙}\) 是还没加重力的墙面比力。零偏和标度在 \(F\) 里是 0，过程噪声写在 \(Q\) 的对角上。IMU 无效时，比力项和 \(\delta b_g\) 对 \(\delta\theta\) 的耦合去掉，航向过程噪声改用轮差角速度噪声。

这些 \(Q\)、\(R\)、\(P_0\) 是 IMU5134 的起步值，写在 `include/wall_fusion.h`。不使用 v2 文档里 FOG 的 \(0.01^\circ/\mathrm{h}\) 和 \(0.0002\,\mathrm{m/s^2}\)。

| 量 | 起步值 |
|---|---|
| \(P_0\) 航向 | \(5^\circ\) |
| \(P_0\) 速度 | \(0.5\,\mathrm{m/s}\) |
| \(P_0\) 位置 | \(1\,\mathrm{m}\) |
| \(P_0\) 加计零偏 | \(0.2\,\mathrm{m/s^2}\) |
| \(P_0\) 陀螺零偏 | \(0.05\,\mathrm{rad/s}\) |
| \(P_0\) 标度 | \(0.05\) |
| 陀螺角随机游走 | \(2\times 10^{-4}\,\mathrm{rad/\sqrt{s}}\) |
| 加计白噪声 | \(0.05\,\mathrm{m/s^2}\) |
| 轮速观测 | \(0.05\,\mathrm{m/s}\)，\(10\,\mathrm{Hz}\)，IGG3 的 \(k_0=5\)、\(k_1=15\) |
| 零速 | \(0.05\,\mathrm{m/s}\)，判静后每拍更新 |
| 侧向 NHC | \(0.02\,\mathrm{m/s}\)，\(10\,\mathrm{Hz}\) |
| 重力航向 | \(0.02\,\mathrm{rad}\) |

---

## 5. 观测方程

三路都写成 \(z=h(x)+v\)，新息是 \(z-\hat z\)。更新 \(x\leftarrow x+K(z-\hat z)\)，\(P\) 用 Joseph 形式，然后把误差加进名义并清零，\(P\) 再对成对称。左右轮速、标度拉回 0 和侧向 NHC 按 \(10\,\mathrm{Hz}\) 采样，各自累加 IMU 步长，满 \(0.1\,\mathrm{s}\) 做一次。名义预测和重力航向仍跟 IMU 节拍。顺序是轮速那一拍上的左轮、右轮、左右标度拉回 0，NHC 到点时做侧向约束，然后每拍都做重力航向。上述更新仅用于运动分支，静止分支见 5.4。网页上的红线就是这条滤波结束后的名义 \((x,y)\) 变到向右、向上之后的轨迹。

### 5.1 左右轮速

轮缘速度优先用转子计数差除以 \(\Delta t\)。角度无效时用车辆域输出轴转速：

\[
v=\mathrm{RPM}\cdot\frac{2\pi}{60}\cdot r
\]

预测用名义前向速度和本拍 \(\omega_{顶}\)。左转时右轮更快：

\[
\begin{aligned}
v_{L,几何} &= v_{前}-\omega_{顶} L/2\\
v_{R,几何} &= v_{前}+\omega_{顶} L/2\\
\hat z_i &= (1+s_i)\,v_{i,几何}
\end{aligned}
\]

观测方程：

\[
z_i=v_{i,测量},\qquad
\hat z_i=(1+s_i)\,v_{i,几何},\qquad
\nu_i=z_i-\hat z_i
\]

\(H_i\) 是 \(1\times 10\)。航向、位置、零偏列是 0，左右轮差不改 \(\theta\)。速度列是 \((1+s_i)(\cos\theta,\sin\theta)\)。左轮标度列是 \(v_{L,几何}\)，右轮标度列是 \(v_{R,几何}\)，都不再乘 \((1+s_i)\)，与 v2 第 5.1 节一致。

左右轮各自做 IGG3，公式与 `hull_ekf.cpp` 的 `igg3_lambda` 相同。先用膨胀前的 \(R\) 算这一拍的新息方差，标准化残差再决定 \(\lambda\)，\(\lambda\) 只乘回该轮的 \(R\)。两个轮子的 \(\tilde v\) 都用更新前的 \(P\)，标度拉回 0、NHC、重力和零速不做这套抗差。

\[
Q_{ii}=H_i P H_i^{\mathrm{T}}+R_{ii},\qquad
\tilde v_i=\frac{|\nu_i|}{\sqrt{Q_{ii}}}
\]

\[
\lambda_i=
\begin{cases}
1, & \tilde v_i\le 5\\[4pt]
\dfrac{\tilde v_i}{5}\left(\dfrac{10}{15-\tilde v_i}\right)^2, & 5<\tilde v_i<15\\[10pt]
10^6, & \tilde v_i\ge 15
\end{cases}
\]

\(k_0=5\)、\(k_1=15\)，与定位 v2 轮速的放宽门槛相同。\(\lambda=10^6\) 时该轮这一拍的增益接近 0。

\[
\begin{aligned}
H_L&=\begin{bmatrix}0&(1+s_L)\cos\theta&(1+s_L)\sin\theta&0&0&0&0&0&v_{L,几何}&0\end{bmatrix}\\
H_R&=\begin{bmatrix}0&(1+s_R)\cos\theta&(1+s_R)\sin\theta&0&0&0&0&0&0&v_{R,几何}\end{bmatrix}
\end{aligned}
\]

\(L=0.36325\,\mathrm{m}\)，\(r=0.020\,\mathrm{m}\)，减速比 36，转子每圈 8192。左符号 \(+1\)，右符号 \(-1\)。转速已经在车辆域，不再乘符号。

墙面比力去掉重力之后，前向速度几乎只由轮速写成，\(s\) 和 \(v_{前}\) 不能分开。若只留上面的轮速观测，标度会把路程吃进 \(s\)，红线按比例缩短。因此每侧再加一条把标度拉回 0 的观测，标准差 \(0.02\)：

\[
z_{s,i}=0,\qquad \hat z=s_i,\qquad
H_{s,L}=\begin{bmatrix}0&0&0&0&0&0&0&0&1&0\end{bmatrix},\qquad
H_{s,R}=\begin{bmatrix}0&0&0&0&0&0&0&0&0&1\end{bmatrix}
\]

### 5.2 侧向 NHC

只留一条软观测，对应 v2 第 5.2 节的右向速度。没有法向那一条。累加 IMU 步长，满 \(0.1\,\mathrm{s}\) 更新一次。

观测方程：

\[
z_{\mathrm{NHC}}=0,\qquad
\hat z=v_{右}=-v_x\sin\theta+v_y\cos\theta,\qquad
\nu=-v_{右}
\]

\[
H_{\mathrm{NHC}}=\begin{bmatrix}0&-\sin\theta&\cos\theta&0&0&0&0&0&0&0\end{bmatrix}
\]

\(H\) 只落在 \(\delta v_x,\delta v_y\)。`wallFusionLateralNhc` 仍是前向路程到墙面的投影，侧向路程在这个函数里按 0 代入；滤波本身不再把侧向路程硬写成 0。

### 5.3 重力航向

墙内两轴先做时间常数 \(0.3\,\mathrm{s}\) 的低通，再沿用第 3.2 节的 \(\theta_g\)。\(0.7g\le n_{xy}\le 1.3g\) 才锁住。锁住时

观测方程：

\[
z_g=\theta_g,\qquad
\hat z=\theta,\qquad
\nu=\mathrm{wrap}(\theta_g-\theta)
\]

\[
H_g=\begin{bmatrix}1&0&0&0&0&0&0&0&0&0\end{bmatrix}
\]

\(H\) 只在 \(\delta\theta\) 上为 1。未锁住则跳过。这代替原来 \(\tau_g=1.5\,\mathrm{s}\) 的互补小步。

### 5.4 静止检测与零速修正

轮速观测更新前，使用上一拍滤波后的平面速度和本拍传感器数据判断是否静止。IMU 有效且窗口未满时暂缓轮速更新，防止空转提前写入速度。

IMU 用窗口 \(N=5\) 的 GLRT，阈值来自 `carvig-tc.conf`：\(\sigma_a=0.05\,\mathrm{m/s^2}\)，\(\sigma_g=0.001745\,\mathrm{rad/s}\)，\(\gamma=50\)。三轴是墙面右、前、顶。

\[
T=\frac{1}{N}\sum_{k=1}^{N}
\left(
\frac{\lVert\omega_k\rVert^2}{\sigma_g^2}
+
\frac{\left\lVert f_k-\dfrac{\|g\|}{\|\bar f\|}\bar f\right\rVert^2}{\sigma_a^2}
\right)
\]

满足以下任一条件即判静。

- 双轮连续 0.1 s 零位移，不限制速度和角速度。任一轮移动即清除该条件。首次编码器锁存不计入时间。
- IMU 的 \(T<\gamma\)，并且 \(\sqrt{v_x^2+v_y^2}<0.05\,\mathrm{m/s}\)。阈值由 WALL_FUSION_ZVU_MAX_MPS 控制。

静止时保持位置与航向，零速更新中将位姿对应的增益行置零。每拍仅做二维零速观测，随后名义速度清零。轮速、标度约束、NHC、重力航向和独立零角速率观测均不参与。恢复运动后重新累计轮速和 NHC 周期。零速观测方差 \(R=(0.05\,\mathrm{m/s})^2\)。

\[
z=0,\qquad \hat z=v_x\ \text{或}\ v_y,\qquad
H_x=\begin{bmatrix}0&1&0&0&0&0&0&0&0&0\end{bmatrix},\qquad
H_y=\begin{bmatrix}0&0&1&0&0&0&0&0&0&0\end{bmatrix}
\]

墙面重力锁定时，已判静或刚对准的前四拍允许额外的空转振动。该分支要求三轴角速度模长小于 4.2°/s、航向轴绝对角速度小于 0.7°/s、比力模长与 g 的差小于 0.16 m/s²，并保持原有的 0.05 m/s 速度门槛。运动途中仍按原 GLRT 和双轮零位移条件进入静止。

墙面重力未锁定时，已静止且速度低于门槛的车允许 GLRT 短暂超限，持续 120 ms 才退出 IMU 判静。未对准且重力未锁定时，静止直接保持位姿并清零速度，避免用错误的重力模型估计零偏。无有效轮速的回放仅验证 IMU 判静，窗口填满后任何一次判动都会终止验证。

若空转振动使 GLRT 持续不通过，轮速可重新进入滤波。反之，真实缓慢起步若一直满足 IMU 判静条件，可能被当作空转。

---

## 6. 停拍、回退、原点

几何不可用、\(\Delta t>0.1\,\mathrm{s}\)、或单侧 \(|\Delta s|>2r\) 时冻结。冻结保持 \(x,y,\theta\) 和速度，本拍不传播 \(P\)。超限那一拍的计数仍然记下。

左右角度都无效，且左右转速也不同时有效：同样冻结。\(\Delta t\le 0\) 只锁存计数。

原点复位只在重力已锁、每一侧至少有角度或转速、并且输出轴转速绝对值不超过 \(2\,\mathrm{RPM}\) 时接受。接受后 \(x=y=0\)，墙面速度清零，位置方差回到初值，\(\theta\) 保持。

---

## 7. 投影算例

车头 \(\theta=30^\circ\)，左右轮各前进 \(2\,\mathrm{mm}\)。投影函数把这段前向路程投到墙上：

\[
\Delta x=2\cos 30^\circ\approx 1.73\,\mathrm{mm},\qquad
\Delta y=2\sin 30^\circ=1.00\,\mathrm{mm}
\]

一步 ESKF 之后的 \(x, y\) 不是这两个数。位置由速度积分，轮速是对前向速度的观测，一拍只能把速度拉向轮缘速度的一部分。
