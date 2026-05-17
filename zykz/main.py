# 引入必要的功能包和API接口
import numpy as np
import control as ct
import matplotlib.pyplot as plt
from pylab import mpl
# 设置中文显示字体
mpl.rcParams["font.sans-serif"] = ["SimHei"]
plt.rcParams['axes.unicode_minus']=False # 修复负号问题
# 科学计数法, 小数精度控制在小数点后3位
np.set_printoptions(precision=4,suppress=True)
#构造线性系统 \dot x = Ax+Bu
A = np.array([
    [-0.0665, 11.5, 0, 0],
    [0, -2.5, 2.5, 0],
    [-9.5, 0, -13.736, -13.736],
    [0.6, 0, 0, 0]
])
B = np.array([[0], [0], [13.736], [0]])
C = np.diag([1.0, 1.0, 1.0, 1.0])
D = np.zeros((4, 1))
#构造出状态方程
sys = ct.ss(A, B, C, D)
# 将状态方程转化为I/O系统描述，定义输入名为controller,输出为四个状态。
state_sys = ct.LinearIOSystem(
    sys, name='state_sys', inputs=('controller'), outputs=('x[0]', 'x[1]','x[2]','x[3]'), states=4 )
# 初始化Q
Q = np.diag([1.0, 1.0, 1.0 , 1.0])
# 解标准的代数黎卡提方程，R=None时，默认R为单位阵
P, L, K = ct.care(A, B, Q, R=None)
# 定义反馈控制器ctrl = -Kx，其中参数u为5维列向量，前4维为四个状态，最后1维为启动触发信号ref
def control_output(t, x, u, params={'control gain': np.zeros((1, 4))}):
    k = params['control gain']  #默认K为0,开环控制
    x = u[:4]
    ctrl = -k @ x
    return ctrl
# 构造控制器 I/O 系统
control_sys = ct.NonlinearIOSystem(
    None, control_output, params={'control gain': K}, name='control_sys',
    inputs=('x[0]', 'x[1]','x[2]','x[3]', 'ref'),
    outputs = 'u')
#构造闭环系统（最优控制）
closed_loop = ct.interconnect(
    (state_sys, control_sys),
    connections=(
        ['state_sys.controller', 'control_sys.u'],
        ['control_sys.x[0]', 'state_sys.x[0]'],
        ['control_sys.x[1]', 'state_sys.x[1]'],
        ['control_sys.x[2]', 'state_sys.x[2]'],
        ['control_sys.x[3]', 'state_sys.x[3]']
    ),
    inplist=['control_sys.ref'],
    inputs=['start'],
    outlist=['state_sys.x[0]','state_sys.x[1]','state_sys.x[2]','state_sys.x[3]'],
    outputs=['x[0]','x[1]','x[2]','x[3]']
)
# 构造控制器 I/O 系统
K1=np.array([1,1,1,1])
control_sys1 = ct.NonlinearIOSystem(
    None, control_output, params={'control gain': K1}, name='control_sys1',
    inputs=('x[0]', 'x[1]','x[2]','x[3]', 'ref'),
    outputs = 'u')
#普通kp反馈
closed_loop1 = ct.interconnect(
    (state_sys, control_sys1),
    connections=(
        ['state_sys.controller', 'control_sys1.u'],
        ['control_sys1.x[0]', 'state_sys.x[0]'],
        ['control_sys1.x[1]', 'state_sys.x[1]'],
        ['control_sys1.x[2]', 'state_sys.x[2]'],
        ['control_sys1.x[3]', 'state_sys.x[3]']
    ),
    inplist=['control_sys1.ref'],
    inputs=['start'],
    outlist=['state_sys.x[0]','state_sys.x[1]','state_sys.x[2]','state_sys.x[3]'],
    outputs=['x[0]','x[1]','x[2]','x[3]']
)
#计算系统响应
t = np.array([i * 0.5 for i in range(100)]) #每隔0.5取一个点进行数值计算
tp = np.linspace(0, 50, 200)
tout, yout = ct.input_output_response(sys, tp, 0, [0, 0.1, 0, 0], t_eval = t) #开环控制的轨迹,按照t的采用分布取值
t1, y1 = ct.input_output_response(closed_loop, tp, 0, [0, 0.1, 0, 0], t_eval = t) #闭环控制的轨迹
fig1 = plt.figure()
plt.plot(tout, yout[1,:],label='开环')
plt.plot(t1, y1[1, :],label='最优')
plt.legend()
fig2 = plt.figure()
t2, y2 = ct.input_output_response(closed_loop1, tp, 0, [0, 0.1, 0, 0], t_eval = t) #闭环控制的轨迹
plt.plot(t1, y1[1, :],label='最优')
plt.plot(t2, y2[1, :],label='Kp')
print(K)
plt.legend()

# 显示图形
plt.show()