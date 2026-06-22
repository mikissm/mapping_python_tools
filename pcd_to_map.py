import open3d as o3d
import numpy as np
from PIL import Image
import tkinter as tk
from tkinter import filedialog, messagebox

points_global = None  # 전역 저장

# =========================
# PCD 로드 + Z 범위 계산
# =========================
def load_pcd():
    global points_global

    file_path = filedialog.askopenfilename(filetypes=[("PCD files", "*.pcd")])
    if not file_path:
        return

    entry_path.delete(0, tk.END)
    entry_path.insert(0, file_path)

    pcd = o3d.io.read_point_cloud(file_path)
    points = np.asarray(pcd.points)

    if len(points) == 0:
        messagebox.showerror("Error", "Empty PCD file!")
        return

    points_global = points

    z_min_val = float(points[:,2].min())
    z_max_val = float(points[:,2].max())

    # UI 업데이트
    label_zrange.config(text=f"Z range: {z_min_val:.2f} ~ {z_max_val:.2f}")

    # 슬라이더 범위 업데이트
    zmin_slider.config(from_=z_min_val, to=z_max_val)
    zmax_slider.config(from_=z_min_val, to=z_max_val)

    zmin_slider.set(z_min_val)
    zmax_slider.set(z_max_val)

# =========================
# 변환
# =========================
def convert_pcd_to_map():
    try:
        global points_global

        if points_global is None:
            messagebox.showerror("Error", "Load PCD first!")
            return

        z_min = float(zmin_slider.get())
        z_max = float(zmax_slider.get())
        resolution = float(entry_res.get())
        threshold = int(entry_thresh.get())

        filtered = points_global[(points_global[:,2] > z_min) & (points_global[:,2] < z_max)]

        if len(filtered) == 0:
            messagebox.showerror("Error", "Filtered point cloud is empty!")
            return

        x_min, x_max = filtered[:,0].min(), filtered[:,0].max()
        y_min, y_max = filtered[:,1].min(), filtered[:,1].max()

        width = int((x_max - x_min) / resolution)
        height = int((y_max - y_min) / resolution)

        count_map = np.zeros((height, width))

        for p in filtered:
            x_idx = int((p[0] - x_min) / resolution)
            y_idx = int((p[1] - y_min) / resolution)

            if 0 <= x_idx < width and 0 <= y_idx < height:
                count_map[y_idx, x_idx] += 1

        grid = np.zeros((height, width), dtype=np.uint8)
        grid[count_map > threshold] = 100

        pgm = np.full((height, width), 254, dtype=np.uint8)
        pgm[grid == 100] = 0

        pgm = np.flipud(pgm)

        save_path = filedialog.asksaveasfilename(defaultextension=".pgm",
                                                 filetypes=[("PGM files", "*.pgm")])

        if not save_path:
            return

        Image.fromarray(pgm).save(save_path)

        yaml_path = save_path.replace(".pgm", ".yaml")

        yaml_content = f"""image: {save_path.split('/')[-1]}
resolution: {resolution}
origin: [{x_min}, {y_min}, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
"""

        with open(yaml_path, "w") as f:
            f.write(yaml_content)

        messagebox.showinfo("Success", "Map generated successfully!")

    except Exception as e:
        messagebox.showerror("Error", str(e))

# =========================
# UI
# =========================
root = tk.Tk()
root.title("PCD → Nav2 Map Generator (Advanced)")

# 파일
tk.Label(root, text="PCD File").grid(row=0, column=0)
entry_path = tk.Entry(root, width=40)
entry_path.grid(row=0, column=1)
tk.Button(root, text="Load", command=load_pcd).grid(row=0, column=2)

# Z 범위 표시
label_zrange = tk.Label(root, text="Z range: -")
label_zrange.grid(row=1, column=1)

# 슬라이더
tk.Label(root, text="Z Min").grid(row=2, column=0)
zmin_slider = tk.Scale(root, from_=-1.0, to=2.0, resolution=0.05, orient=tk.HORIZONTAL)
zmin_slider.grid(row=2, column=1)

tk.Label(root, text="Z Max").grid(row=3, column=0)
zmax_slider = tk.Scale(root, from_=-1.0, to=2.0, resolution=0.05, orient=tk.HORIZONTAL)
zmax_slider.grid(row=3, column=1)

# resolution
tk.Label(root, text="Resolution").grid(row=4, column=0)
entry_res = tk.Entry(root)
entry_res.insert(0, "0.05")
entry_res.grid(row=4, column=1)

# threshold
tk.Label(root, text="Point Threshold").grid(row=5, column=0)
entry_thresh = tk.Entry(root)
entry_thresh.insert(0, "2")
entry_thresh.grid(row=5, column=1)

# 실행
tk.Button(root, text="Generate Map", command=convert_pcd_to_map,
          bg="green", fg="white").grid(row=6, column=1)

root.mainloop()