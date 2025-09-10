import tkinter as tk
from tkinter import ttk, messagebox
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.patches import Circle
import numpy as np
import math
import threading
import time

class Node:
    """节点类 - 表示连杆系统中的关节点"""
    def __init__(self, x, y, is_fixed=False, node_id=None):
        self.x = x
        self.y = y
        self.is_fixed = is_fixed  # 是否为固定节点
        self.id = node_id
        self.velocity_x = 0
        self.velocity_y = 0
        
class Link:
    """连杆类 - 表示两个节点之间的连杆"""
    def __init__(self, node1, node2, length=None, is_actuated=False, angular_velocity=0):
        self.node1 = node1
        self.node2 = node2
        self.length = length or self.calculate_length()
        self.is_actuated = is_actuated  # 是否为驱动杆
        self.angular_velocity = math.radians(angular_velocity)  # 角速度(rad/s)
        self.current_angle = self.calculate_angle()
        self.initial_angle = self.current_angle
        
    def calculate_length(self):
        dx = self.node2.x - self.node1.x
        dy = self.node2.y - self.node1.y
        return math.sqrt(dx*dx + dy*dy)
        
    def calculate_angle(self):
        dx = self.node2.x - self.node1.x
        dy = self.node2.y - self.node1.y
        return math.atan2(dy, dx)

class LinkageSimulator:
    def __init__(self):
        self.root = tk.Tk()
        self.root.title("机械连杆模拟软件")
        self.root.geometry("1200x800")
        self.root.configure(bg="#2c3e50")
        
        # 数据结构
        self.nodes = []
        self.links = []
        self.trails = {}  # 存储轨迹点
        self.node_counter = 0
        
        # 仿真状态
        self.is_running = False
        self.simulation_thread = None
        self.time = 0
        self.dt = 0.02  # 时间步长
        self.speed_factor = 1.0
        
        # 交互状态
        self.current_mode = "add_node"
        self.selected_node = None
        self.temp_link_start = None
        
        self.setup_ui()
        self.setup_plot()
        self.bind_events()
        
    def setup_ui(self):
        """设置用户界面"""
        # 创建主框架
        main_frame = tk.Frame(self.root, bg="#2c3e50")
        main_frame.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)
        
        # 左侧控制面板
        control_frame = tk.Frame(main_frame, bg="#34495e", width=300)
        control_frame.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 10))
        control_frame.pack_propagate(False)
        
        # 右侧绘图区域
        plot_frame = tk.Frame(main_frame, bg="#ecf0f1")
        plot_frame.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)
        
        self.setup_control_panel(control_frame)
        self.setup_plot_area(plot_frame)
        
    def setup_control_panel(self, parent):
        """设置控制面板"""
        # 标题
        title_label = tk.Label(parent, text="🔗 连杆模拟控制", 
                              font=("Arial", 16, "bold"), 
                              bg="#34495e", fg="white")
        title_label.pack(pady=20)
        
        # 模式选择区
        mode_frame = tk.LabelFrame(parent, text="操作模式", 
                                  font=("Arial", 12, "bold"),
                                  bg="#34495e", fg="white")
        mode_frame.pack(fill=tk.X, padx=20, pady=10)
        
        self.mode_var = tk.StringVar(value="add_node")
        modes = [
            ("添加节点", "add_node"),
            ("添加连杆", "add_link"),
            ("移动节点", "move_node"),
            ("删除", "delete")
        ]
        
        for i, (text, mode) in enumerate(modes):
            rb = tk.Radiobutton(mode_frame, text=text, variable=self.mode_var, 
                               value=mode, bg="#34495e", fg="white",
                               selectcolor="#2c3e50", font=("Arial", 10))
            rb.pack(anchor=tk.W, padx=10, pady=2)
        
        # 仿真控制区
        sim_frame = tk.LabelFrame(parent, text="仿真控制", 
                                 font=("Arial", 12, "bold"),
                                 bg="#34495e", fg="white")
        sim_frame.pack(fill=tk.X, padx=20, pady=10)
        
        button_style = {"bg": "#3498db", "fg": "white", "font": ("Arial", 10, "bold"),
                       "relief": "flat", "cursor": "hand2"}
        
        self.start_btn = tk.Button(sim_frame, text="▶ 开始仿真", 
                                  command=self.start_simulation, **button_style)
        self.start_btn.pack(fill=tk.X, padx=10, pady=2)
        
        self.stop_btn = tk.Button(sim_frame, text="⏸ 停止仿真", 
                                 command=self.stop_simulation, **button_style)
        self.stop_btn.pack(fill=tk.X, padx=10, pady=2)
        
        self.reset_btn = tk.Button(sim_frame, text="🔄 重置", 
                                  command=self.reset_simulation, **button_style)
        self.reset_btn.pack(fill=tk.X, padx=10, pady=2)
        
        self.clear_btn = tk.Button(sim_frame, text="🧹 清除轨迹", 
                                  command=self.clear_trails, **button_style)
        self.clear_btn.pack(fill=tk.X, padx=10, pady=2)
        
        # 速度控制
        speed_frame = tk.Frame(sim_frame, bg="#34495e")
        speed_frame.pack(fill=tk.X, padx=10, pady=5)
        
        tk.Label(speed_frame, text="仿真速度:", bg="#34495e", 
                fg="white", font=("Arial", 10)).pack(side=tk.LEFT)
        
        self.speed_var = tk.DoubleVar(value=1.0)
        speed_scale = tk.Scale(speed_frame, from_=0.1, to=3.0, resolution=0.1,
                              orient=tk.HORIZONTAL, variable=self.speed_var,
                              bg="#34495e", fg="white", highlightthickness=0)
        speed_scale.pack(side=tk.RIGHT, fill=tk.X, expand=True)
        
        # 参数设置区
        param_frame = tk.LabelFrame(parent, text="连杆参数", 
                                   font=("Arial", 12, "bold"),
                                   bg="#34495e", fg="white")
        param_frame.pack(fill=tk.X, padx=20, pady=10)
        
        # 连杆长度
        length_frame = tk.Frame(param_frame, bg="#34495e")
        length_frame.pack(fill=tk.X, padx=10, pady=5)
        tk.Label(length_frame, text="长度:", bg="#34495e", 
                fg="white", font=("Arial", 10)).pack(side=tk.LEFT)
        self.length_var = tk.DoubleVar(value=100.0)
        tk.Entry(length_frame, textvariable=self.length_var, width=10,
                font=("Arial", 10)).pack(side=tk.RIGHT)
        
        # 角速度
        velocity_frame = tk.Frame(param_frame, bg="#34495e")
        velocity_frame.pack(fill=tk.X, padx=10, pady=5)
        tk.Label(velocity_frame, text="角速度(°/s):", bg="#34495e", 
                fg="white", font=("Arial", 10)).pack(side=tk.LEFT)
        self.angular_velocity_var = tk.DoubleVar(value=90.0)
        tk.Entry(velocity_frame, textvariable=self.angular_velocity_var, width=10,
                font=("Arial", 10)).pack(side=tk.RIGHT)
        
        # 驱动杆选项
        self.is_actuated_var = tk.BooleanVar()
        tk.Checkbutton(param_frame, text="设为驱动杆", 
                      variable=self.is_actuated_var,
                      bg="#34495e", fg="white", 
                      selectcolor="#2c3e50", font=("Arial", 10)).pack(padx=10, pady=5)
        
        # 系统信息区
        info_frame = tk.LabelFrame(parent, text="系统信息", 
                                  font=("Arial", 12, "bold"),
                                  bg="#34495e", fg="white")
        info_frame.pack(fill=tk.X, padx=20, pady=10)
        
        self.info_text = tk.Text(info_frame, height=8, width=30, 
                                font=("Courier", 9), bg="#2c3e50", fg="white")
        self.info_text.pack(padx=10, pady=10)
        
        self.update_info()
        
    def setup_plot_area(self, parent):
        """设置绘图区域"""
        self.fig, self.ax = plt.subplots(figsize=(8, 6))
        self.fig.patch.set_facecolor('#ecf0f1')
        self.ax.set_facecolor('#ffffff')
        
        self.canvas = FigureCanvasTkAgg(self.fig, parent)
        self.canvas.draw()
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        
    def setup_plot(self):
        """设置绘图参数"""
        self.ax.set_xlim(-300, 300)
        self.ax.set_ylim(-300, 300)
        self.ax.set_aspect('equal')
        self.ax.grid(True, alpha=0.3)
        self.ax.set_title("机械连杆系统仿真", fontsize=14, fontweight='bold')
        
    def bind_events(self):
        """绑定事件"""
        self.canvas.mpl_connect('button_press_event', self.on_mouse_click)
        self.canvas.mpl_connect('button_release_event', self.on_mouse_release)
        self.canvas.mpl_connect('motion_notify_event', self.on_mouse_move)
        
    def on_mouse_click(self, event):
        """鼠标点击事件"""
        if event.inaxes != self.ax:
            return
            
        x, y = event.xdata, event.ydata
        mode = self.mode_var.get()
        
        if mode == "add_node":
            self.add_node(x, y)
        elif mode == "add_link":
            self.handle_link_creation(x, y)
        elif mode == "move_node":
            self.start_node_drag(x, y)
        elif mode == "delete":
            self.delete_element(x, y)
            
    def on_mouse_release(self, event):
        """鼠标释放事件"""
        self.selected_node = None
        
    def on_mouse_move(self, event):
        """鼠标移动事件"""
        if event.inaxes != self.ax or not self.selected_node:
            return
            
        x, y = event.xdata, event.ydata
        if self.mode_var.get() == "move_node" and not self.is_running:
            self.selected_node.x = x
            self.selected_node.y = y
            self.update_plot()
            
    def add_node(self, x, y):
        """添加节点"""
        self.node_counter += 1
        # 第一个节点默认设为固定节点
        is_fixed = len(self.nodes) == 0
        node = Node(x, y, is_fixed, self.node_counter)
        self.nodes.append(node)
        self.trails[node.id] = {'x': [], 'y': []}
        self.update_plot()
        self.update_info()
        
    def handle_link_creation(self, x, y):
        """处理连杆创建"""
        clicked_node = self.find_nearest_node(x, y, threshold=20)
        
        if not clicked_node:
            messagebox.showwarning("警告", "请点击节点来创建连杆")
            return
            
        if self.temp_link_start is None:
            self.temp_link_start = clicked_node
            messagebox.showinfo("提示", f"已选择起始节点 {clicked_node.id}，请选择终止节点")
        else:
            if clicked_node != self.temp_link_start:
                length = self.length_var.get()
                angular_velocity = self.angular_velocity_var.get()
                is_actuated = self.is_actuated_var.get()
                
                link = Link(self.temp_link_start, clicked_node, length, 
                           is_actuated, angular_velocity)
                self.links.append(link)
                
                messagebox.showinfo("成功", 
                    f"已创建连杆：节点{self.temp_link_start.id} -> 节点{clicked_node.id}")
            else:
                messagebox.showwarning("警告", "不能连接同一个节点")
                
            self.temp_link_start = None
            self.update_plot()
            self.update_info()
            
    def start_node_drag(self, x, y):
        """开始拖拽节点"""
        if self.is_running:
            messagebox.showwarning("警告", "仿真运行时不能移动节点")
            return
            
        self.selected_node = self.find_nearest_node(x, y, threshold=20)
        if self.selected_node and self.selected_node.is_fixed:
            messagebox.showwarning("警告", "固定节点不能移动")
            self.selected_node = None
            
    def delete_element(self, x, y):
        """删除元素"""
        if self.is_running:
            messagebox.showwarning("警告", "仿真运行时不能删除元素")
            return
            
        # 先尝试删除节点
        node = self.find_nearest_node(x, y, threshold=20)
        if node:
            if node.is_fixed:
                messagebox.showwarning("警告", "不能删除固定节点")
                return
                
            # 删除相关连杆
            self.links = [link for link in self.links 
                         if link.node1 != node and link.node2 != node]
            
            # 删除节点
            self.nodes.remove(node)
            if node.id in self.trails:
                del self.trails[node.id]
                
            self.update_plot()
            self.update_info()
            messagebox.showinfo("成功", f"已删除节点 {node.id}")
            return
            
        # 尝试删除连杆
        link = self.find_nearest_link(x, y, threshold=10)
        if link:
            self.links.remove(link)
            self.update_plot()
            self.update_info()
            messagebox.showinfo("成功", "已删除连杆")
            
    def find_nearest_node(self, x, y, threshold=20):
        """查找最近的节点"""
        min_dist = float('inf')
        nearest_node = None
        
        for node in self.nodes:
            dist = math.sqrt((node.x - x)**2 + (node.y - y)**2)
            if dist < threshold and dist < min_dist:
                min_dist = dist
                nearest_node = node
                
        return nearest_node
        
    def find_nearest_link(self, x, y, threshold=10):
        """查找最近的连杆"""
        for link in self.links:
            # 计算点到线段的距离
            dist = self.point_to_line_distance(x, y, 
                                              link.node1.x, link.node1.y,
                                              link.node2.x, link.node2.y)
            if dist < threshold:
                return link
        return None
        
    def point_to_line_distance(self, px, py, x1, y1, x2, y2):
        """计算点到线段的距离"""
        A = px - x1
        B = py - y1
        C = x2 - x1
        D = y2 - y1
        
        dot = A * C + B * D
        len_sq = C * C + D * D
        
        if len_sq == 0:
            return math.sqrt(A*A + B*B)
            
        param = dot / len_sq
        
        if param < 0:
            xx, yy = x1, y1
        elif param > 1:
            xx, yy = x2, y2
        else:
            xx = x1 + param * C
            yy = y1 + param * D
            
        dx = px - xx
        dy = py - yy
        return math.sqrt(dx*dx + dy*dy)
        
    def start_simulation(self):
        """开始仿真"""
        if len(self.links) == 0:
            messagebox.showwarning("警告", "请先创建连杆系统")
            return
            
        if not self.is_running:
            self.is_running = True
            self.simulation_thread = threading.Thread(target=self.simulation_loop)
            self.simulation_thread.daemon = True
            self.simulation_thread.start()
            
    def stop_simulation(self):
        """停止仿真"""
        self.is_running = False
        
    def reset_simulation(self):
        """重置仿真"""
        self.stop_simulation()
        self.time = 0
        self.clear_trails()
        
        # 重置所有连杆角度
        for link in self.links:
            link.current_angle = link.initial_angle
            
        self.update_plot()
        
    def clear_trails(self):
        """清除轨迹"""
        for node_id in self.trails:
            self.trails[node_id] = {'x': [], 'y': []}
        self.update_plot()
        
    def simulation_loop(self):
        """仿真循环"""
        while self.is_running:
            self.time += self.dt * self.speed_var.get()
            self.update_mechanism()
            self.record_trails()
            
            # 更新显示
            self.root.after(0, self.update_plot)
            
            time.sleep(self.dt)
            
    def update_mechanism(self):
        """更新机构运动"""
        # 更新驱动杆
        for link in self.links:
            if link.is_actuated and link.node1.is_fixed:
                # 计算新位置
                angle = link.initial_angle + link.angular_velocity * self.time
                link.current_angle = angle
                
                # 更新从动节点位置
                link.node2.x = link.node1.x + link.length * math.cos(angle)
                link.node2.y = link.node1.y + link.length * math.sin(angle)
                
        # 约束求解（简化版本）
        for _ in range(10):  # 迭代求解
            for link in self.links:
                if not link.is_actuated:
                    self.constrain_link(link)
                    
    def constrain_link(self, link):
        """约束连杆长度"""
        dx = link.node2.x - link.node1.x
        dy = link.node2.y - link.node1.y
        current_length = math.sqrt(dx*dx + dy*dy)
        
        if current_length > 0:
            correction = (link.length - current_length) / current_length * 0.5
            
            if not link.node1.is_fixed and not link.node2.is_fixed:
                # 两个节点都可以移动
                link.node1.x -= dx * correction
                link.node1.y -= dy * correction
                link.node2.x += dx * correction
                link.node2.y += dy * correction
            elif link.node1.is_fixed:
                # 只有node2可以移动
                factor = (link.length / current_length) if current_length > 0 else 0
                link.node2.x = link.node1.x + dx * factor
                link.node2.y = link.node1.y + dy * factor
            elif link.node2.is_fixed:
                # 只有node1可以移动
                factor = (link.length / current_length) if current_length > 0 else 0
                link.node1.x = link.node2.x - dx * factor
                link.node1.y = link.node2.y - dy * factor
                
    def record_trails(self):
        """记录轨迹"""
        for node in self.nodes:
            if not node.is_fixed:  # 只记录非固定节点的轨迹
                trail = self.trails[node.id]
                trail['x'].append(node.x)
                trail['y'].append(node.y)
                
                # 限制轨迹长度
                max_trail_length = 500
                if len(trail['x']) > max_trail_length:
                    trail['x'] = trail['x'][-max_trail_length:]
                    trail['y'] = trail['y'][-max_trail_length:]
                    
    def update_plot(self):
        """更新绘图"""
        self.ax.clear()
        self.setup_plot()
        
        # 绘制轨迹
        for node_id, trail in self.trails.items():
            if len(trail['x']) > 1:
                self.ax.plot(trail['x'], trail['y'], 
                           alpha=0.6, linewidth=1, color='gray')
                
        # 绘制连杆
        for link in self.links:
            color = 'red' if link.is_actuated else 'blue'
            linewidth = 3 if link.is_actuated else 2
            self.ax.plot([link.node1.x, link.node2.x], 
                        [link.node1.y, link.node2.y], 
                        color=color, linewidth=linewidth)
                        
        # 绘制节点
        for node in self.nodes:
            color = 'red' if node.is_fixed else 'blue'
            size = 12 if node.is_fixed else 8
            self.ax.scatter(node.x, node.y, c=color, s=size**2, 
                           edgecolors='black', linewidth=2, zorder=5)
            
            # 添加节点标签
            self.ax.annotate(f'{node.id}', (node.x, node.y), 
                           xytext=(5, 5), textcoords='offset points',
                           fontsize=10, fontweight='bold')
                           
        self.canvas.draw()
        
    def update_info(self):
        """更新信息显示"""
        info_text = f"""节点数量: {len(self.nodes)}
连杆数量: {len(self.links)}
仿真时间: {self.time:.2f}s
状态: {'运行中' if self.is_running else '停止'}

节点信息:
"""
        for node in self.nodes:
            info_text += f"节点{node.id}: ({'固定' if node.is_fixed else '自由'})\n"
            
        info_text += "\n连杆信息:\n"
        for i, link in enumerate(self.links):
            info_text += f"连杆{i+1}: {link.node1.id}->{link.node2.id} "
            info_text += f"({'驱动' if link.is_actuated else '从动'})\n"
            
        self.info_text.delete(1.0, tk.END)
        self.info_text.insert(1.0, info_text)
        
    def run(self):
        """运行应用程序"""
        self.root.mainloop()

if __name__ == "__main__":
    app = LinkageSimulator()
    app.run()