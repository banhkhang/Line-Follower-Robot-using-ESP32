% =========================================================================
%  HeThongRobotDoLine.m
%  Xuất sơ đồ khối CHU TRÌNH TÍN HIỆU TOÀN HỆ THỐNG cho phiên bản firmware
%  gọn nhẹ độc lập (No-WiFi, nhánh NoWifi_OnlyLineTracking_IRSCalib_Code):
%    - 2 chức năng duy nhất qua nút BOOT (GPIO0):
%        (1) Nhấn 1 lần -> Chạy bám line + cân tải HX711 + dừng trạm/đích
%        (2) Nhấn giữ >= 2s -> Hiệu chuẩn 7 mắt TCRT5000 & lưu Flash NVS
%    - Đầy đủ biến trạng thái, tín hiệu, tham số hiệu chỉnh bền vững (Robust),
%      phân tầng đa tần số 2 nhân ESP32 (Core 1: 200 Hz; Core 0: 200/100 Hz
%      & SMC thích nghi 60-90 ms).
%
%  Phong cách đồng bộ với XuatSoDoToanHeThong.m (Times New Roman, vector SVG).
%  Không yêu cầu bất kỳ Toolbox nào ngoài MATLAB chuẩn.
%
%  Đầu ra trong thư mục figures/:
%   1) HeThongRobotDoLine_Mau.svg       (Bản màu học thuật - Vector)
%   2) HeThongRobotDoLine_Mau.png       (Bản màu 300 DPI)
%   3) HeThongRobotDoLine_TrangDen.svg  (Bản trắng-đen in ấn - Vector)
%   4) HeThongRobotDoLine_TrangDen.png  (Bản trắng-đen 300 DPI)
% =========================================================================
clear; clc; close all;

out_dir = fullfile(pwd, 'figures');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

set(0, 'DefaultAxesFontName', 'Times New Roman');
set(0, 'DefaultTextFontName', 'Times New Roman');
set(0, 'DefaultFigureColor',  'w');

% Xuất cả 2 phiên bản: Bản màu học thuật & Bản trắng-đen chuẩn in ấn báo cáo
render_standalone_system_diagram(false, out_dir);
render_standalone_system_diagram(true,  out_dir);

fprintf('\nHOÀN TẤT! Đã xuất đầy đủ sơ đồ HeThongRobotDoLine (SVG + PNG 300 DPI) vào figures/.\n');


%% =========================================================================
%  HÀM CHÍNH VẼ SƠ ĐỒ TOÀN HỆ THỐNG ĐỘC LẬP (KHÔNG GIAN TỌA ĐỘ 476 x 316 mm)
% =========================================================================
function render_standalone_system_diagram(bw_mode, out_dir)

    % --- Bảng màu (Chế độ màu học thuật vs Trắng-Đen chuẩn in ấn) ---
    if bw_mode
        C_BLACK  = [0.08, 0.08, 0.08];
        C_BLUE   = [0.12, 0.12, 0.12];
        C_RED    = [0.15, 0.15, 0.15];
        C_GREEN  = [0.12, 0.12, 0.12];
        C_ORANGE = [0.20, 0.20, 0.20];
        C_PURPLE = [0.15, 0.15, 0.15];
        C_TEAL   = [0.12, 0.12, 0.12];
        C_GRAY   = [0.40, 0.40, 0.40];

        Z_UI_BG  = [0.97, 0.97, 0.97];
        Z_LD_BG  = [0.97, 0.97, 0.97];
        Z_OUT_BG = [0.98, 0.98, 0.98];
        Z_IN_BG  = [0.96, 0.96, 0.96];
        Z_PHY_BG = [0.97, 0.97, 0.97];
        Z_SEN_BG = [0.98, 0.98, 0.98];
        BOX_BG   = [1.00, 1.00, 1.00];
        BOX_HI   = [0.94, 0.94, 0.94];
    else
        C_BLACK  = [0.10, 0.10, 0.12];
        C_BLUE   = [0.00, 0.30, 0.65];   % Vòng ngoài / Kênh A (Phải) / Core 0
        C_RED    = [0.76, 0.12, 0.12];   % Kênh B (Trái) / Watchdog / Adaptive Trigger
        C_GREEN  = [0.00, 0.46, 0.32];   % Chuỗi cảm biến 7S / Lọc / Quan sát
        C_ORANGE = [0.80, 0.38, 0.00];   % Loadcell HX711 / Lập lịch tham số
        C_PURPLE = [0.42, 0.16, 0.60];   % Giao diện BOOT-LED1 / Calib / Flash NVS
        C_TEAL   = [0.00, 0.45, 0.55];   % Vòng trong Core 1 / Odometry / Sync 200Hz
        C_GRAY   = [0.40, 0.42, 0.46];

        Z_UI_BG  = [0.96, 0.94, 0.99];
        Z_LD_BG  = [1.00, 0.96, 0.91];
        Z_OUT_BG = [0.93, 0.96, 1.00];
        Z_IN_BG  = [0.92, 0.98, 0.98];
        Z_PHY_BG = [0.96, 0.96, 0.97];
        Z_SEN_BG = [0.92, 0.98, 0.95];
        BOX_BG   = [1.00, 1.00, 1.00];
        BOX_HI   = [0.98, 0.99, 1.00];
    end

    % Khổ lớn tỉ lệ A3 ngang (47.6 cm x 31.6 cm) -> chữ & ký hiệu toán sắc nét tuyệt đối
    fig = figure('Units', 'centimeters', 'Position', [0.5 0.5 47.6 31.6], 'Visible', 'off');
    ax  = axes(fig, 'Position', [0.006 0.006 0.988 0.988]);
    hold(ax, 'on');
    xlim(ax, [0 476]); ylim(ax, [0 316]);
    daspect(ax, [1 1 1]); axis(ax, 'off');

    % =====================================================================
    % TIÊU ĐỀ TỔNG THỂ (y = 299..315)
    % =====================================================================
    text(ax, 238, 311.2, ...
        'CHU TRÌNH TÍN HIỆU TOÀN HỆ THỐNG ROBOT BÁM LINE & TẢI HÀNG (PHIÊN BẢN ĐỘC LẬP GỌN NHẸ — NO WI-FI)', ...
        'HorizontalAlignment', 'center', 'FontSize', 13.6, 'FontWeight', 'bold', 'Color', C_BLACK);
    text(ax, 238, 304.6, ...
        'ESP32-WROOM-32E (Core 0 / Core 1, 251 KB)  |  7\times TCRT5000 (ADC1+ADC2) + HX711 + NVS  |  B = 0,180 m, d_1 = 0,055 m, L_{xe} = 0,240 m, D = 0,065 m, v_{req} = 0,50 m/s', ...
        'HorizontalAlignment', 'center', 'FontSize', 9.0, 'FontAngle', 'italic', 'Color', C_GRAY);

    % =====================================================================
    % 1. VẼ 6 KHUNG PHÂN VÙNG KIẾN TRÚC (CÓ HÀNH LANG BUS RỘNG GIỮA CÁC TẦNG)
    % =====================================================================
    % Tầng trên: y = 236..291 (Hành lang trên cùng cho m_load: y = 291..300)
    draw_zone(ax, 6,   236, 202, 55, Z_UI_BG,  C_PURPLE, ...
        'VÙNG 1: GIAO DIỆN NGƯỜI DÙNG (BOOT / LED1), HIỆU CHUẨN 7 MẮT & FLASH NVS (CORE 0)');
    draw_zone(ax, 220, 236, 170, 55, Z_LD_BG,  C_ORANGE, ...
        'VÙNG 2: ĐO TẢI TRỌNG HX711 (10 SPS) & BỘ LUẬT LẬP LỊCH THAM SỐ 2-DOF PI');

    % Hành lang giữa Tầng 1 và Tầng 2: y = 218..236 (cao 18 mm -> 0 chồng chữ!)
    % Tầng giữa: y = 95..218 (cao 123 mm)
    draw_zone(ax, 6,   95,  202, 123, Z_OUT_BG, C_BLUE, ...
        'VÙNG 3: VÒNG ĐIỀU KHIỂN BÁM LINE BÊN NGOÀI — CORE 0 (200 Hz \rightarrow 100 Hz \rightarrow SMC 60–90 ms)');
    draw_zone(ax, 220, 95,  170, 123, Z_IN_BG,  C_TEAL, ...
        'VÙNG 4: VÒNG ĐIỀU KHIỂN VẬN TỐC BÊN TRONG — CORE 1 (GPTIMER 200 Hz, T_s = 5 ms)');

    % Vùng 5 (Phải): y = 95..291 (chạy dọc toàn bộ 2 tầng trên & giữa)
    draw_zone(ax, 400, 95,  70,  196, Z_PHY_BG, C_BLACK, ...
        'VÙNG 5: ĐỐI TƯỢNG VẬT LÝ');

    % Hành lang giữa Tầng 2 và Tầng 3: y = 71..95 (cao 24 mm cho 3 tuyến bus độc lập!)
    % Tầng dưới (Vùng 6): y = 8..71 (cao 63 mm)
    draw_zone(ax, 6,   8,   464, 63,  Z_SEN_BG, C_GREEN, ...
        'VÙNG 6: CHUỖI ĐO QUANG HỌC 7\times TCRT5000 (200 Hz), TÁCH NHÁNH Y GAUSS-NEWTON (100 Hz) & BỘ QUAN SÁT LUENBERGER THÍCH NGHI (100 Hz)');

    % =====================================================================
    % 2. VÙNG 1: GIAO DIỆN BOOT/LED1 — HIỆU CHUẨN 7S — FLASH NVS (y = 241..283)
    % =====================================================================
    draw_box(ax, 11, 241, 64, 42, BOX_BG, C_PURPLE, 1.25, { ...
        '\bfĐiều phối Độc lập & Nút BOOT', ...
        'app.c + usr\_led.c (Boot ~2,2s)', ...
        '• BOOT (IO0) | LED1 (IO2)', ...
        '• Khởi động: Coast \rightarrow NVS \rightarrow Tare 2s', ...
        '• Nhấn 1 lần (\geq35ms): Đếm 3s \rightarrow Chạy', ...
        '• Đang chạy: giữ \geq150ms \rightarrow Phanh khẩn', ...
        '• Giữ \geq2,0s \rightarrow Quy trình Calib 7S'}, 6.65, C_BLACK);

    draw_box(ax, 88, 241, 60, 42, BOX_BG, C_PURPLE, 1.25, { ...
        '\bfHiệu chuẩn Quét 7 mắt TCRT', ...
        'sensor\_service\_calibrate\_sweep', ...
        '• Cảnh báo: LED1 1s ON / 1s OFF \times3', ...
        '• Quét 100 Hz (2\times), LED1 sáng liên tục', ...
        '• Tìm min\_val[7], max\_val[7]', ...
        '• Lề 10%: R_b=min+0,1\Delta, R_w=max-0,1\Delta', ...
        '• Nhấn BOOT 1 lần \rightarrow Lưu & tắt LED1'}, 6.55, C_BLACK);

    draw_box(ax, 159, 241, 44, 42, BOX_BG, C_PURPLE, 1.25, { ...
        '\bfBộ nhớ Flash NVS', ...
        'nvs\_flash (0x9000)', ...
        '• NS: "line\_cal"', ...
        '• Key: "tcrt7\_v1"', ...
        '• Magic: 0x4C433756', ...
        '• Blob: r\_white[7],', ...
        '  r\_black[7] (int32)'}, 6.55, C_BLACK);

    % Kết nối nội bộ Vùng 1
    draw_arrow(ax, 75, 267, 88, 267, C_PURPLE, 1.15, '-');
    text(ax, 81.5, 271.5, {'LONG', '\geq2,0s'}, 'HorizontalAlignment', 'center', 'FontSize', 6.1, 'FontWeight', 'bold', 'Color', C_PURPLE);
    draw_arrow(ax, 88, 252, 75, 252, C_PURPLE, 1.05, '--');
    text(ax, 81.5, 247.8, 'done', 'HorizontalAlignment', 'center', 'FontSize', 6.1, 'Color', C_PURPLE);

    draw_double_arrow(ax, 148, 262, 159, 262, C_PURPLE, 1.1, '-');
    text(ax, 153.5, 269.0, {'R_w[7]', 'R_b[7]'}, 'HorizontalAlignment', 'center', 'FontSize', 6.0, 'FontWeight', 'bold', 'Color', C_PURPLE);

    % =====================================================================
    % 3. VÙNG 2: LOADCELL HX711 & BỘ LUẬT LẬP LỊCH THAM SỐ (y = 241..283)
    % =====================================================================
    draw_box(ax, 225, 241, 41, 42, BOX_BG, C_ORANGE, 1.25, { ...
        '\bfLoadcell + HX711', ...
        'hx711.c (10 SPS)', ...
        '• DOUT (IO14)', ...
        '• PD\_SCK (IO27)', ...
        '• Kênh A, Gain 128', ...
        '• Tare: 10 mẫu (0 kg)', ...
        '• ADC 24-bit: raw_{24b}'}, 6.65, C_BLACK);

    draw_box(ax, 277, 241, 51, 42, BOX_BG, C_ORANGE, 1.25, { ...
        '\bfXử lý & Phân loại tải', ...
        'loadcell\_service.c', ...
        '• net = raw_{24b} - offset_{tare}', ...
        '• m_g = |net / 388,7| (AUTO\_ABS)', ...
        '• Khóa: g > 700g, |g-anchor|\leq50g', ...
        '  ổn định t_{stable} \geq 1,20 s', ...
        '• <1500g \rightarrow 1kg | \geq1500g \rightarrow 2kg'}, 6.55, C_BLACK);

    draw_box(ax, 338, 241, 47, 42, BOX_BG, C_ORANGE, 1.25, { ...
        '\bfLuật Tham số PI', ...
        'vel\_ctrl\_apply\_payload', ...
        '• K_{p,A} = 291 + 67,6m', ...
        '• K_{p,B} = 326,7 + 79,7m', ...
        '• K_{i,A/B} = 2064 / 1968', ...
        '• u_{dz,A/B} = 4,51+2,78m /', ...
        '  7,32+5,21m | e_{bd}=0,02+5e^{-3}m'}, 6.35, C_BLACK);

    draw_arrow(ax, 266, 262, 277, 262, C_ORANGE, 1.15, '-');
    text(ax, 271.5, 266.0, 'raw_{24b}', 'HorizontalAlignment', 'center', 'FontSize', 6.4, 'FontWeight', 'bold', 'Color', C_ORANGE);
    draw_arrow(ax, 328, 262, 338, 262, C_ORANGE, 1.15, '-');
    text(ax, 333.0, 266.0, 'm_{load}', 'HorizontalAlignment', 'center', 'FontSize', 6.4, 'FontWeight', 'bold', 'Color', C_ORANGE);

    % Khối hàng m_load trên hành lang trên cùng y = 295.5 (HOÀN TOÀN TRÊN Zone 2 & Zone 5!)
    plot(ax, [208 245.5], [295.5 295.5], '-', 'Color', C_ORANGE, 'LineWidth', 1.25);
    text(ax, 224, 298.5, 'Khối hàng m_{load} \in \{0, 1, 2\} kg', 'HorizontalAlignment', 'center', ...
        'FontSize', 7.4, 'FontWeight', 'bold', 'Color', C_ORANGE);
    draw_dot(ax, 245.5, 295.5, C_ORANGE);
    draw_arrow(ax, 245.5, 295.5, 245.5, 283, C_ORANGE, 1.15, '-');
    draw_polyline_arrow(ax, [245.5 295.5; 435 295.5; 435 280], C_ORANGE, 1.15, '-');

    % =====================================================================
    % 4. VÙNG 3: VÒNG NGOÀI CORE 0 (y = 99..210)
    % =====================================================================
    % 3A: Mission FSM & Watchdogs (y = 160..209)
    draw_box(ax, 14, 160, 110, 49, BOX_BG, C_BLUE, 1.3, { ...
        '\bfMáy Trạng thái Nhiệm vụ & Watchdog An toàn (mission\_ctrl.c)', ...
        '• FSM: TO\_LOAD \rightarrow LOAD\_AXLE\_ALIGN (+100mm) \rightarrow WAIT\_LOAD (HX711)', ...
        '  \rightarrow TO\_GOAL (Y-zone) \rightarrow GOAL\_AXLE\_ALIGN (+d_1) \rightarrow STOPPED\_GOAL (2s)', ...
        '• Vạch ngang (s\geq1,65m): n_{act}\geq5, ΣI>3,60 (7S), 3 nhịp \rightarrow s_{tgt} = s_{cb} + 100mm', ...
        '• Hết vạch EOL (s\geq4,50m): ΣI<1,65 (7S), 3 nhịp \rightarrow d_{adv} = d_1 - 3mm', ...
        '• Phanh động theo v_{act}: s \geq s_{mốc} - d_{brake}(v_{act}, m) | Stop: mất line/e_2>16mm 2s'}, 6.55, C_BLACK);

    % 3B: Velocity Profiler (y = 160..209)
    draw_box(ax, 136, 160, 66, 49, BOX_BG, C_BLUE, 1.3, { ...
        '\bfQuy hoạch Vận tốc dài', ...
        '(outer\_smc.c — 100 Hz)', ...
        '• Giảm tốc về v_{align}=0,16 m/s:', ...
        '  d_{dec}=150mm, mgn=15mm (a=0,83)', ...
        '• Chặng 2: bù -45mm + 15/60mm (1/2kg)', ...
        '• Cosine ngã ba Y (s\in[1,80..2,90]m):', ...
        '  v_{junc} \in [0,32..0,50] m/s', ...
        '• v_{cmd}=min(v_{prof},v_{junc}) | Đích: \omega=0'}, 6.50, C_BLACK);

    % 3C: Adaptive SMC Scheduler (y = 100..146)
    draw_box(ax, 14, 100, 74, 46, BOX_BG, C_RED, 1.25, { ...
        '\bfLập lịch Chu kỳ SMC Thích nghi', ...
        '(outer\_smc\_step\_adaptive, 100 Hz)', ...
        '• Xác lập 2 bánh vòng trong:', ...
        '  |v_{ref,i}-v_{act,i}| \leq max(0,035; 8%v_{ref})', ...
        '• Đủ t_{dwell}\geq10ms & \Deltat\geqT_{s,min}(55ms)', ...
        '• Early-release: đổi dấu e_2 / e_2\cdot\omega<0', ...
        '• Trần \Deltat\geqT_{s,max}(90ms) \rightarrow \Deltat_{SMC}\in[60..90]ms'}, 6.45, C_BLACK);

    % 3D: Integral SMC Controller (y = 100..146)
    draw_box(ax, 102, 100, 100, 46, BOX_HI, C_BLUE, 1.4, { ...
        '\bfIntegral SMC Bền vững — Doria-Cerezo (outer\_smc.c)', ...
        '• z_{int}\leftarrow clip(z_{int}+k_i e_{2,filt}\Deltat_{SMC},\pm8mm) (k_i=1,05, t>0,3s)', ...
        '• \sigma = e_{2,filt} + \beta ê_3 + z_{int} (\beta=0,016) | sat(\sigma/\phi_{bl}) (\phi_{bl}=26mm)', ...
        '• u_{eq}=[v_{eff}(sin(ê_3)+\beta ĉ)+\alpha_v k_i e_{2,filt}]/(d_1+\beta), \alpha_v=v_{eff}/v_{req}', ...
        '• \omega_{raw}=u_{eq}+\alpha_v[k/(d_1+\beta)]sat(\sigma/\phi_{bl}) (k=0,19, \omega_{max}=2,60)', ...
        '• Slew-rate: cùng chiều |\Delta\omega|\leq1,25 | đảo chiều cắt 0 (\pm0,875)'}, 6.45, C_BLACK);

    % Kết nối nội bộ Vùng 3 (HOÀN TOÀN KHÔNG ĐÈ NHAU)
    draw_arrow(ax, 124, 184, 136, 184, C_BLUE, 1.15, '-');
    text(ax, 130, 190.5, {'mstate,', 'd_{rem}'}, 'HorizontalAlignment', 'center', 'FontSize', 6.3, 'Color', C_BLUE);

    draw_arrow(ax, 88, 123, 102, 123, C_RED, 1.2, '--');
    text(ax, 95, 130.0, {'trig,', '\Deltat_{SMC}'}, 'HorizontalAlignment', 'center', 'FontSize', 6.4, 'FontWeight', 'bold', 'Color', C_RED);

    % v_eff_ctrl từ 3B xuống 3D tại x = 169
    draw_arrow(ax, 169, 160, 169, 146, C_BLUE, 1.15, '-');
    text(ax, 172.0, 156.2, 'v_{eff}', 'HorizontalAlignment', 'left', 'FontSize', 6.7, ...
        'FontWeight', 'bold', 'Color', C_BLUE, 'BackgroundColor', Z_OUT_BG, 'Margin', 0.2);

    % =====================================================================
    % 5. VÙNG 4: VÒNG TRONG CORE 1 (y = 99..210)
    %    LƯU Ý ĐÚNG CỰC TÍNH PHẦN CỨNG THỰC: Motor A = PHẢI (S7), Motor B = TRÁI (S1)
    % =====================================================================
    % 4A: S-curve & Inverse Differential Kinematics
    draw_box(ax, 225, 146, 36, 45, BOX_BG, C_TEAL, 1.25, { ...
        '\bfS-Curve bậc 3 &', ...
        '\bfĐộng học nghịch', ...
        'drive\_service.c', ...
        'v(\tau)=v_0+\Deltav(3\tau^2-2\tau^3)', ...
        'T_{sc}=0,8s, a\leq0,94m/s^2', ...
        'v_A=v_{eff}+(B/2)\omega', ...
        'v_B=v_{eff}-(B/2)\omega', ...
        'kẹp v_{lo}=0 (v>0)'}, 6.15, C_BLACK);

    % KÊNH A (Bánh PHẢI — phía S7 — y = 163..208)
    draw_sum_x(ax, 275, 197, 3.0, C_BLUE);
    text(ax, 270.4, 199.6, '+', 'FontSize', 8.5, 'FontWeight', 'bold', 'Color', C_BLUE);
    text(ax, 277.4, 192.2, '–', 'FontSize', 9.5, 'FontWeight', 'bold', 'Color', C_BLUE);

    draw_box(ax, 284, 185, 45, 24, BOX_BG, C_BLUE, 1.25, { ...
        '\bf2-DOF PI (Kênh A)', ...
        'u_{ff,A}=86v_{A,ref}+u_{dz,A}', ...
        'Tustin I_A (|e_A|<e_{band})', ...
        'Anti-Plug / Short Brake'}, 6.25, C_BLACK);

    draw_box(ax, 338, 185, 47, 24, BOX_BG, C_BLUE, 1.25, { ...
        '\bf6N137 + DRV8871 (A)', ...
        '\bfĐộng cơ A (PHẢI - S7)', ...
        'PWM 10kHz 12b (IO12/13)', ...
        'JGB37-520 (30:1)'}, 6.25, C_BLACK);

    draw_box(ax, 299, 162, 69, 15, BOX_BG, C_BLUE, 1.1, { ...
        '\bfEncoder Hall A (IO21/19, dir=-1) — M/T 1x ISR', ...
        'N_{1x}=330, lọc EMI<80\mus, chặn gai \rightarrow v_{A,đo}, N_A'}, 6.15, C_BLACK);

    % KÊNH B (Bánh TRÁI — phía S1 — y = 102..148)
    draw_sum_x(ax, 275, 139, 3.0, C_RED);
    text(ax, 270.4, 141.6, '+', 'FontSize', 8.5, 'FontWeight', 'bold', 'Color', C_RED);
    text(ax, 277.4, 134.2, '–', 'FontSize', 9.5, 'FontWeight', 'bold', 'Color', C_RED);

    draw_box(ax, 284, 127, 45, 24, BOX_BG, C_RED, 1.25, { ...
        '\bf2-DOF PI (Kênh B)', ...
        'u_{ff,B}=82v_{B,ref}+u_{dz,B}', ...
        'Tustin I_B (|e_B|<e_{band})', ...
        'Anti-Plug / Short Brake'}, 6.25, C_BLACK);

    draw_box(ax, 338, 127, 47, 24, BOX_BG, C_RED, 1.25, { ...
        '\bf6N137 + DRV8871 (B)', ...
        '\bfĐộng cơ B (TRÁI - S1)', ...
        'PWM 10kHz 12b (IO16/15)', ...
        'JGB37-520 (30:1)'}, 6.25, C_BLACK);

    draw_box(ax, 299, 103, 69, 15, BOX_BG, C_RED, 1.1, { ...
        '\bfEncoder Hall B (IO18/17, dir=+1) — M/T 1x ISR', ...
        'N_{1x}=330, \Deltat_{\mus} (1\mus), \omega_{gc}=30 rad/s \rightarrow v_{B,đo}, N_B'}, 6.15, C_BLACK);

    % 4D: Forward Kinematics, Odometry & 200 Hz Sync
    draw_box(ax, 225, 100, 62, 30, BOX_HI, C_TEAL, 1.25, { ...
        '\bfĐộng học thuận & Odometry', ...
        '• v_{act} = 0,5(v_A + v_B)', ...
        '• \omega_{act} = (v_A - v_B) / B', ...
        '• s_{enc} = 0,5(\DeltaN_A+\DeltaN_B)\cdot C/330', ...
        '• Notify 200Hz (jitter < 10\mus)'}, 6.35, C_BLACK);

    % Nối bên trong Vùng 4 (Kênh A — Phải)
    draw_polyline_arrow(ax, [261 178; 266 178; 266 197; 272 197], C_BLUE, 1.1, '-');
    text(ax, 262, 201.0, 'v_{A,ref}', 'HorizontalAlignment', 'center', 'FontSize', 6.6, 'FontWeight', 'bold', 'Color', C_BLUE);
    draw_arrow(ax, 278, 197, 284, 197, C_BLUE, 1.1, '-');
    text(ax, 281, 200.2, 'e_A', 'HorizontalAlignment', 'center', 'FontSize', 6.4, 'Color', C_BLUE);
    draw_arrow(ax, 329, 197, 338, 197, C_BLUE, 1.1, '-');
    text(ax, 333.5, 200.2, 'u_A%', 'HorizontalAlignment', 'center', 'FontSize', 6.4, 'FontWeight', 'bold', 'Color', C_BLUE);
    draw_arrow(ax, 385, 197, 405, 197, C_BLUE, 1.25, '-');
    text(ax, 395, 200.8, 'v_A', 'HorizontalAlignment', 'center', 'FontSize', 7.3, 'FontWeight', 'bold', 'Color', C_BLUE);

    % Hồi tiếp Encoder A
    draw_dot(ax, 388, 197, C_BLUE);
    draw_polyline_arrow(ax, [388 197; 388 169.5; 368 169.5], C_BLUE, 1.05, '-');
    draw_polyline_arrow(ax, [299 169.5; 275 169.5; 275 194], C_BLUE, 1.05, '-');
    text(ax, 288, 172.8, 'v_{A,đo}', 'HorizontalAlignment', 'center', 'FontSize', 6.5, 'Color', C_BLUE);
    draw_dot(ax, 280, 169.5, C_BLUE);
    draw_polyline_arrow(ax, [280 169.5; 280 157; 265 157; 265 130], C_TEAL, 0.95, ':');

    % Nối bên trong Vùng 4 (Kênh B — Trái)
    draw_polyline_arrow(ax, [261 160; 266 160; 266 139; 272 139], C_RED, 1.1, '-');
    text(ax, 260, 134.5, 'v_{B,ref}', 'HorizontalAlignment', 'center', 'FontSize', 6.6, 'FontWeight', 'bold', 'Color', C_RED);
    draw_arrow(ax, 278, 139, 284, 139, C_RED, 1.1, '-');
    text(ax, 281, 142.2, 'e_B', 'HorizontalAlignment', 'center', 'FontSize', 6.4, 'Color', C_RED);
    draw_arrow(ax, 329, 139, 338, 139, C_RED, 1.1, '-');
    text(ax, 333.5, 142.2, 'u_B%', 'HorizontalAlignment', 'center', 'FontSize', 6.4, 'FontWeight', 'bold', 'Color', C_RED);
    draw_arrow(ax, 385, 139, 405, 139, C_RED, 1.25, '-');
    text(ax, 395, 142.8, 'v_B', 'HorizontalAlignment', 'center', 'FontSize', 7.3, 'FontWeight', 'bold', 'Color', C_RED);

    % Hồi tiếp Encoder B
    draw_dot(ax, 388, 139, C_RED);
    draw_polyline_arrow(ax, [388 139; 388 110.5; 368 110.5], C_RED, 1.05, '-');
    draw_polyline_arrow(ax, [299 110.5; 275 110.5; 275 136], C_RED, 1.05, '-');
    text(ax, 292, 106.5, 'v_{B,đo}', 'HorizontalAlignment', 'center', 'FontSize', 6.4, 'Color', C_RED);
    draw_dot(ax, 291, 110.5, C_RED);
    draw_arrow(ax, 291, 110.5, 287, 110.5, C_TEAL, 0.95, ':');

    % =====================================================================
    % 6. VÙNG 5: ĐỐI TƯỢNG VẬT LÝ (SA BÀN & ROBOT VI SAI 2 BÁNH)
    % =====================================================================
    draw_box(ax, 405, 220, 60, 60, BOX_BG, C_BLACK, 1.2, { ...
        '\bfMôi trường Sa bàn', ...
        '• Nền trắng, line đen 26mm', ...
        '• Chặng 1: 2,000 m', ...
        '  Vạch ngang 26\times50 mm', ...
        '  Vùng tải: \pm150 mm', ...
        '• Chặng 2: Ngã ba Y + U R500', ...
        '  1kg Trái | 2kg Phải', ...
        '• Đích: 4,709m (không vạch)', ...
        '• Chỉ tiêu: \pm3mm / \pm5mm'}, 6.5, C_BLACK);

    draw_box(ax, 405, 105, 60, 105, BOX_HI, C_BLACK, 1.4, { ...
        '\bfRobot Vi sai 2 Bánh', ...
        '\bftrên Mặt bạt Sa bàn', ...
        '• Dài L=240mm, Rộng 136mm', ...
        '• Dẫn động trước (B=0,18m)', ...
        '  Bánh tự do sau (152 mm)', ...
        '• d_1=55mm | m_{xe}=1,3kg', ...
        '  CoG: 37 / 49 / 57 mm', ...
        '• Động học sai số (ISO):', ...
        '  de_2/dt = v\cdot sin(e_3) - d_1\omega', ...
        '  de_3/dt = c(s)\cdot v - \omega', ...
        '• Vị trí dãy cảm biến:', ...
        '  x_1 = x + d_1 cos(\phi)', ...
        '  y_1 = y + d_1 sin(\phi)'}, 6.45, C_BLACK);

    draw_arrow(ax, 435, 220, 435, 210, C_BLACK, 1.05, '--');
    text(ax, 449.5, 215.0, 'c(s), vạch', 'HorizontalAlignment', 'center', 'FontSize', 6.4, 'Color', C_GRAY);

    % =====================================================================
    % 7. VÙNG 6: CHUỖI CẢM BIẾN 7x TCRT5000, LỌC & QUAN SÁT (y = 12..62)
    % =====================================================================
    draw_box(ax, 386, 12, 79, 50, BOX_BG, C_GREEN, 1.25, { ...
        '\bfDãy 7\times TCRT5000 + MOSFET IR', ...
        '(tcrt5000.c — 200 Hz, 0 ngắt phụ)', ...
        '• S1..S6 (ADC1: IO36,39,34,35,32,33)', ...
        '• S7 (ADC2: IO25 — tự do 100%, No Wi-Fi)', ...
        '• Cổng phát hồng ngoại: CTRL (IO26)', ...
        '• Khử nền: V_{net} = V_{off} - V_{on} (80\mus)', ...
        '• Oversample 2\times (~0,8ms) | Mặc định 7S'}, 6.45, C_BLACK);

    draw_box(ax, 291, 12, 81, 50, BOX_BG, C_GREEN, 1.25, { ...
        '\bfChuẩn hóa, Gating đỉnh I_{eff}', ...
        '\bf& Đổi hệ trục (sensor\_service.c)', ...
        '• norm_i = (R_{w,i}-V_{net,i})/(R_{w,i}-R_{b,i})', ...
        '• I_{eff,i} = norm_i/100 - 0,12 (cắt <0,06)', ...
        '• Trọng tâm quanh đỉnh: |y_k-y_{peak}|\leq20mm', ...
        '  \rightarrow triệt nhiễu nền ở 2 mắt mép S1, S7', ...
        '• PCB (S1=-27) \rightarrow ISO: e_{2,raw} = -pos\cdot10^{-3}'}, 6.25, C_BLACK);

    draw_box(ax, 198, 12, 79, 50, BOX_BG, C_GREEN, 1.25, { ...
        '\bfTách nhánh chữ Y Gauss-Newton', ...
        '(outer\_estimator.c — 100 Hz)', ...
        '• Cửa sổ: s_{enc} \in [2,00..2,65] m', ...
        '• Kích hoạt: ΣI_g > 3,05 (7S) / 2,95 (5S)', ...
        '• Gating |y_k-e_{pred}|\leq21mm, 3 vòng lặp', ...
        '• Mẫu tanh Padé [3/2], IRLS bất đối xứng:', ...
        '  1kg (+1 Trái) | 2kg (-1 Phải), kẹp \pm26mm'}, 6.45, C_BLACK);

    draw_box(ax, 106, 12, 78, 50, BOX_BG, C_GREEN, 1.25, { ...
        '\bfBộ lọc Tiền xử lý Alpha-Beta', ...
        '(outer\_estimator.c — 200 / 100 Hz)', ...
        '• \omega_{n,f} = 75 rad/s, \zeta_f = 0,95', ...
        '• Bộ lọc bậc 2 không trễ pha xác lập', ...
        '• e_{2,pred} = e_{2,filt} + v_{e2,filt}\cdot T_s', ...
        '• Ngoài Y: cập nhật 200 Hz từ e_{2,raw}', ...
        '• Trong Y: cập nhật 100 Hz từ e_{2,Y}'}, 6.50, C_BLACK);

    draw_box(ax, 14, 12, 78, 50, BOX_HI, C_GREEN, 1.35, { ...
        '\bfBộ Quan sát Luenberger Bền vững', ...
        '(outer\_estimator.c — 100 Hz, T_s=10ms)', ...
        '• Độ cong: ĉ = LPF(\omega_{act}/max(|v|,0,3), 350ms)', ...
        '  (f_c\approx0,45Hz, |ĉ|\leq2,2 \rightarrow triệt lắc 1,5Hz)', ...
        '• Trộn cực theo |e_{2,filt} - ê_2|:', ...
        '  slow(0,87;0,91) \leftrightarrow fast(0,75;0,80)', ...
        '• Ackermann (L_{d1}, L_{d2}) \rightarrow ê_2, ê_3, ĉ'}, 6.45, C_BLACK);

    % Nối chuỗi ngang trong Vùng 6 (Phải -> Trái)
    draw_arrow(ax, 386, 37.0, 372, 37.0, C_GREEN, 1.2, '-');
    text(ax, 379, 42.3, {'V_{net}', '[1..7]'}, 'HorizontalAlignment', 'center', 'FontSize', 6.4, 'FontWeight', 'bold', 'Color', C_GREEN);

    draw_arrow(ax, 291, 37.0, 277, 37.0, C_GREEN, 1.2, '-');
    text(ax, 284, 42.8, {'I_{eff}[7],', 'ΣI, e_{2,raw}'}, 'HorizontalAlignment', 'center', 'FontSize', 6.2, 'FontWeight', 'bold', 'Color', C_GREEN);

    draw_arrow(ax, 198, 37.0, 184, 37.0, C_GREEN, 1.2, '-');
    text(ax, 191, 42.3, {'e_{2,Y} /', 'e_{2,raw}'}, 'HorizontalAlignment', 'center', 'FontSize', 6.3, 'FontWeight', 'bold', 'Color', C_GREEN);

    draw_arrow(ax, 106, 37.0, 92, 37.0, C_GREEN, 1.2, '-');
    text(ax, 99, 41.0, 'e_{2,filt}', 'HorizontalAlignment', 'center', 'FontSize', 6.6, 'FontWeight', 'bold', 'Color', C_GREEN);

    % =====================================================================
    % 8. CÁC TUYẾN BUS LIÊN VÙNG TRÊN CÁC HÀNH LANG RIÊNG BIỆT (0 CHỒNG CHỮ)
    % =====================================================================

    % --- A) Robot (Vùng 5) -> TCRT5000 (Vùng 6A) ---
    draw_arrow(ax, 435, 105, 435, 62, C_BLACK, 1.3, '-');
    text(ax, 435, 83.0, {'(x_1, y_1, \phi)', 'quang học'}, 'HorizontalAlignment', 'center', ...
        'FontSize', 6.9, 'FontWeight', 'bold', 'Color', C_BLACK, 'BackgroundColor', 'w', 'Margin', 0.8);

    % --- B) Vùng 3 (SMC & Profiler) -> Vùng 4A (Drive Service Core 1) qua hành lang x = 208..220 ---
    % v_cmd từ 3B (202, 180) -> 4A (225, 180)
    draw_arrow(ax, 202, 180, 225, 180, C_BLUE, 1.35, '-');
    text(ax, 213.5, 184.2, 'v_{cmd}', 'HorizontalAlignment', 'center', 'FontSize', 7.2, 'FontWeight', 'bold', 'Color', C_BLUE);

    % Brake / S-curve / reset_odom từ 3A (118, 160) -> rãnh y=153 -> x=210 -> y=168 -> 4A (225, 168)
    draw_polyline_arrow(ax, [118 160; 118 153; 210 153; 210 168; 225 168], C_RED, 1.0, '--');
    text(ax, 213.5, 171.6, 'Brake/S-c', 'HorizontalAlignment', 'center', 'FontSize', 6.0, 'FontWeight', 'bold', 'Color', C_RED, 'BackgroundColor', 'w', 'Margin', 0.2);

    % w_cmd từ 3D (202, 123) -> x=214 -> y=156 -> 4A (225, 156)
    draw_polyline_arrow(ax, [202 123; 214 123; 214 156; 225 156], C_BLUE, 1.35, '-');
    text(ax, 214, 139.0, '\omega_{cmd}', 'HorizontalAlignment', 'center', ...
        'FontSize', 7.2, 'FontWeight', 'bold', 'Color', C_BLUE, 'BackgroundColor', 'w', 'Margin', 0.4);

    % --- C) HÀNH LANG TRÊN (y = 218..236): Vùng 1 & Vùng 2 -> Vùng 3 & Vùng 4 ---
    % C1: Luật tham số (2C) -> 2-DOF PI (A - Phải) & 2-DOF PI (B - Trái)
    plot(ax, [361.5 361.5], [241 225.5], '--', 'Color', C_ORANGE, 'LineWidth', 1.2);
    draw_polyline_arrow(ax, [361.5 225.5; 306.5 225.5; 306.5 209], C_ORANGE, 1.2, '--');
    text(ax, 334, 229.5, 'K_{p,A}, u_{dz,A}, e_{band}', 'HorizontalAlignment', 'center', ...
        'FontSize', 6.7, 'FontWeight', 'bold', 'Color', C_ORANGE, 'BackgroundColor', 'w', 'Margin', 0.3);

    % Nhánh xuống Kênh B đi theo khe x = 333.5 (giữa 2-DOF PI và DRV8871)
    draw_dot(ax, 333.5, 225.5, C_ORANGE);
    draw_polyline_arrow(ax, [333.5 225.5; 333.5 156; 306.5 156; 306.5 151], C_ORANGE, 1.15, '--');
    text(ax, 319, 158.5, 'K_{p,B}, u_{dz,B}', 'HorizontalAlignment', 'center', ...
        'FontSize', 6.3, 'FontWeight', 'bold', 'Color', C_ORANGE, 'BackgroundColor', 'w', 'Margin', 0.3);

    % C2: Phân loại tải m_g, load_class (2B) -> Mission FSM (3A) tại y = 230.5 (vào x = 108)
    plot(ax, [302.5 302.5], [241 230.5], '-', 'Color', C_ORANGE, 'LineWidth', 1.15);
    draw_polyline_arrow(ax, [302.5 230.5; 108 230.5; 108 209], C_ORANGE, 1.15, '-');
    text(ax, 254, 233.0, 'm_g, load\_class \in \{1 kg (Trái), 2 kg (Phải)\}', ...
        'HorizontalAlignment', 'center', 'FontSize', 6.8, 'FontWeight', 'bold', 'Color', C_ORANGE, ...
        'BackgroundColor', 'w', 'Margin', 0.3);

    % Rẽ nhánh load_class xuống Gauss-Newton (6C) qua khe x = 217.5 -> y = 75.5
    draw_dot(ax, 217.5, 230.5, C_ORANGE);
    plot(ax, [217.5 217.5], [230.5 75.5], ':', 'Color', C_ORANGE, 'LineWidth', 1.15);
    draw_polyline_arrow(ax, [217.5 75.5; 234 75.5; 234 62], C_ORANGE, 1.15, ':');
    text(ax, 225.5, 78.2, '1/2 kg', 'HorizontalAlignment', 'center', 'FontSize', 6.2, 'FontWeight', 'bold', 'Color', C_ORANGE);

    % C3: Lệnh khởi chạy & dừng từ Nút BOOT / app.c (1A) -> Mission FSM (3A)
    draw_arrow(ax, 28, 241, 28, 209, C_PURPLE, 1.2, '-');
    text(ax, 28, 224.0, 'START (3s), STOP', 'HorizontalAlignment', 'center', ...
        'FontSize', 6.3, 'FontWeight', 'bold', 'Color', C_PURPLE, 'BackgroundColor', 'w', 'Margin', 0.3);

    % C4: Trạng thái LED1 / Kết thúc nhiệm vụ từ Mission FSM (3A) -> app.c (1A) (nét đứt)
    draw_arrow(ax, 66, 209, 66, 241, C_PURPLE, 1.05, '--');
    text(ax, 66, 224.0, 'stop\_reason, LED1', 'HorizontalAlignment', 'center', ...
        'FontSize', 6.2, 'Color', C_PURPLE, 'BackgroundColor', 'w', 'Margin', 0.3);

    % C5: NVS calib từ 1C -> 6B theo rãnh dọc x = 205.5 -> hành lang y = 75.5
    draw_polyline_arrow(ax, [203 249; 205.5 249; 205.5 75.5; 331.5 75.5; 331.5 62], C_PURPLE, 1.0, ':');
    text(ax, 298, 78.2, 'NVS: R_w[7], R_b[7] & Profile 7S', 'HorizontalAlignment', 'center', ...
        'FontSize', 6.4, 'FontWeight', 'bold', 'Color', C_PURPLE, 'BackgroundColor', 'w', 'Margin', 0.3);

    % --- D) HÀNH LANG DƯỚI (y = 71..95): 3 TUYẾN BUS ĐỘC LẬP, KHÔNG ĐÈ ZONE 6 ---

    % Tuyến D1 (y = 90.0): Bus Core 1 -> Core 0 (v_act, w_act, s_enc, v_A/B,ref, v_A/B,đo, 200Hz Notify)
    plot(ax, [256 256], [100 90.0], '-', 'Color', C_TEAL, 'LineWidth', 1.25);
    plot(ax, [256 52],  [90.0 90.0], '-', 'Color', C_TEAL, 'LineWidth', 1.25);

    % Rẽ lên 3C (Adaptive Scheduler)
    draw_dot(ax, 52, 90.0, C_TEAL);
    draw_arrow(ax, 52, 90.0, 52, 100, C_TEAL, 1.15, '-');
    % Rẽ xuống 6E (Luenberger Observer)
    draw_arrow(ax, 52, 90.0, 52, 62, C_TEAL, 1.15, '-');
    % Rẽ xuống 6C (Gauss-Newton: s_enc mở cửa sổ ngã ba Y)
    draw_dot(ax, 250, 90.0, C_TEAL);
    draw_arrow(ax, 250, 90.0, 250, 62, C_TEAL, 1.05, '-');
    text(ax, 255.0, 83.0, 's_{enc}', 'HorizontalAlignment', 'left', 'FontSize', 6.5, 'FontWeight', 'bold', 'Color', C_TEAL);
    % Rẽ lên 3A/3B (s_enc, v_act) đi gọn theo rãnh bên phải 3D (x = 204.0 -> y=149.8 -> 3B & 3A)
    draw_dot(ax, 204.0, 90.0, C_TEAL);
    draw_polyline_arrow(ax, [204.0 90.0; 204.0 149.8; 152 149.8; 152 160], C_TEAL, 1.0, '-');
    draw_dot(ax, 152, 149.8, C_TEAL);
    draw_polyline_arrow(ax, [152 149.8; 105 149.8; 105 160], C_TEAL, 1.0, '-');

    % Tuyến D2 (y = 83.0): Hồi tiếp Ước lượng (6E: ê_3, ĉ) & Bộ lọc (6D: e_2,filt) -> Vùng 3D (SMC)
    draw_polyline_arrow(ax, [28 62; 28 83.0; 118 83.0; 118 100], C_GREEN, 1.25, '-');
    text(ax, 76, 85.3, 'ê_3 [rad], ĉ [1/m]', 'HorizontalAlignment', 'center', ...
        'FontSize', 6.7, 'FontWeight', 'bold', 'Color', C_GREEN, 'BackgroundColor', 'w', 'Margin', 0.3);

    draw_arrow(ax, 145, 62, 145, 100, C_GREEN, 1.25, '-');
    text(ax, 155, 83.0, 'e_{2,filt}', 'HorizontalAlignment', 'center', ...
        'FontSize', 6.8, 'FontWeight', 'bold', 'Color', C_GREEN, 'BackgroundColor', 'w', 'Margin', 0.3);

    % Đặt nhãn Bus Core 1 -> Core 0 SAU các đường dọc để nền trắng che gọn điểm cắt
    text(ax, 154, 92.2, 'Bus Core 1 \rightarrow Core 0: v_{act}, \omega_{act}, s_{enc}, v_{A/B,ref}, v_{A/B,đo}, Notify 200 Hz', ...
        'HorizontalAlignment', 'center', 'FontSize', 6.7, 'FontWeight', 'bold', 'Color', C_TEAL, ...
        'BackgroundColor', 'w', 'Margin', 0.35);

    % Tuyến D3 (y = 75.5 -> biên trái x = 9.2): e_2,filt, ΣI, n_act, line_ok -> 3A (Watchdog)
    draw_dot(ax, 145, 75.5, C_GREEN);
    draw_polyline_arrow(ax, [145 75.5; 9.2 75.5; 9.2 184; 14 184], C_GREEN, 1.05, '--');
    text(ax, 92, 77.6, 'e_{2,filt}, ΣI, n_{act}, line\_ok \rightarrow Watchdog & Vạch', ...
        'HorizontalAlignment', 'center', 'FontSize', 6.3, 'FontWeight', 'bold', 'Color', C_GREEN, ...
        'BackgroundColor', 'w', 'Margin', 0.3);

    % =====================================================================
    % 9. CHÚ GIẢI PHÂN TẦNG TẦN SỐ & QUY ƯỚC NÉT VẼ (y = 3.0)
    % =====================================================================
    text(ax, 238, 3.0, ...
        'Quy ước: Nét liền = Luồng tín hiệu thời gian thực   |   Nét đứt = Lập lịch tham số / Xung kích / Ngắt an toàn   |   Nét chấm = NVS / Phân loại nhánh   |   Đa tần số: Core 1 (200 Hz) \leftrightarrow Core 0 (200 Hz cảm biến 7S / 100 Hz Observer+GN / 60–90 ms SMC)', ...
        'HorizontalAlignment', 'center', 'FontSize', 7.3, 'FontAngle', 'italic', 'Color', C_GRAY);

    % =====================================================================
    % 10. XUẤT FILE SVG (VECTOR) & PNG (300 DPI)
    % =====================================================================
    if bw_mode
        base_name = 'HeThongRobotDoLine_TrangDen';
    else
        base_name = 'HeThongRobotDoLine_Mau';
    end

    svg_path = fullfile(out_dir, [base_name '.svg']);
    png_path = fullfile(out_dir, [base_name '.png']);

    export_fig_svg(fig, svg_path);
    export_fig_png(fig, png_path, 300);
    close(fig);

    fprintf('Đã xuất:\n  - %s\n  - %s\n', svg_path, png_path);
end


%% =========================================================================
%  CÁC HÀM PHỤ TRỢ VẼ VECTOR (ĐỒNG BỘ VỚI XuatSoDoToanHeThong.m)
% =========================================================================

function draw_zone(ax, x, y, w, h, fcol, ecol, title_str)
    rx = min(0.05, 4.0 / w);
    ry = min(0.05, 4.0 / h);
    rectangle(ax, 'Position', [x, y, w, h], 'Curvature', [rx ry], ...
        'FaceColor', fcol, 'EdgeColor', ecol, 'LineWidth', 1.1, 'LineStyle', '--');
    text(ax, x + 3.2, y + h - 3.2, title_str, ...
        'HorizontalAlignment', 'left', 'VerticalAlignment', 'middle', ...
        'FontSize', 7.6, 'FontWeight', 'bold', 'Color', ecol);
end

function draw_box(ax, x, y, w, h, fcol, ecol, lw, lines, fsz, tcol)
    rx = min(0.18, 2.8 / w);
    ry = min(0.18, 2.8 / h);
    rectangle(ax, 'Position', [x, y, w, h], 'Curvature', [rx ry], ...
        'FaceColor', fcol, 'EdgeColor', ecol, 'LineWidth', lw);
    text(ax, x + w/2, y + h/2, lines, 'HorizontalAlignment', 'center', ...
        'VerticalAlignment', 'middle', 'FontSize', fsz, 'Color', tcol);
end

function draw_sum_x(ax, cx, cy, r, col)
    th = linspace(0, 2*pi, 60);
    patch(ax, cx + r*cos(th), cy + r*sin(th), 'w', 'EdgeColor', col, 'LineWidth', 1.15);
    d = r * cos(pi/4);
    plot(ax, [cx - d, cx + d], [cy - d, cy + d], '-', 'Color', col, 'LineWidth', 0.9);
    plot(ax, [cx - d, cx + d], [cy + d, cy - d], '-', 'Color', col, 'LineWidth', 0.9);
end

function draw_dot(ax, x, y, col)
    plot(ax, x, y, 'o', 'Color', col, 'MarkerFaceColor', col, 'MarkerSize', 3.6);
end

function draw_arrow(ax, x1, y1, x2, y2, col, lw, ls)
    dx = x2 - x1; dy = y2 - y1;
    L = hypot(dx, dy);
    if L < 1e-6, return; end
    ux = dx / L; uy = dy / L;
    px = -uy;    py = ux;
    hlen = min(2.6, 0.45 * L);
    hw   = 1.0;
    plot(ax, [x1, x2 - 0.72*hlen*ux], [y1, y2 - 0.72*hlen*uy], ...
        'LineStyle', ls, 'Color', col, 'LineWidth', lw);
    vx = [x2, x2 - hlen*ux + hw*px, x2 - hlen*ux - hw*px];
    vy = [y2, y2 - hlen*uy + hw*py, y2 - hlen*uy - hw*py];
    patch(ax, vx, vy, col, 'EdgeColor', 'none');
end

function draw_double_arrow(ax, x1, y1, x2, y2, col, lw, ls)
    dx = x2 - x1; dy = y2 - y1;
    L = hypot(dx, dy);
    if L < 1e-6, return; end
    ux = dx / L; uy = dy / L;
    px = -uy;    py = ux;
    hlen = min(2.4, 0.35 * L);
    hw   = 0.95;
    plot(ax, [x1 + 0.72*hlen*ux, x2 - 0.72*hlen*ux], ...
             [y1 + 0.72*hlen*uy, y2 - 0.72*hlen*uy], ...
             'LineStyle', ls, 'Color', col, 'LineWidth', lw);
    patch(ax, [x2, x2 - hlen*ux + hw*px, x2 - hlen*ux - hw*px], ...
              [y2, y2 - hlen*uy + hw*py, y2 - hlen*uy - hw*py], col, 'EdgeColor', 'none');
    patch(ax, [x1, x1 + hlen*ux + hw*px, x1 + hlen*ux - hw*px], ...
              [y1, y1 + hlen*uy + hw*py, y1 + hlen*uy - hw*py], col, 'EdgeColor', 'none');
end

function draw_polyline_arrow(ax, pts, col, lw, ls)
    n = size(pts, 1);
    if n < 2, return; end
    if n > 2
        plot(ax, pts(1:n-1, 1), pts(1:n-1, 2), 'LineStyle', ls, 'Color', col, 'LineWidth', lw);
    end
    draw_arrow(ax, pts(n-1, 1), pts(n-1, 2), pts(n, 1), pts(n, 2), col, lw, ls);
end

function export_fig_svg(fig, filepath)
    try
        exportgraphics(fig, filepath, 'ContentType', 'vector');
    catch
        pos = get(fig, 'Position');
        set(fig, 'Renderer', 'painters', ...
            'PaperUnits', 'centimeters', ...
            'PaperSize', pos(3:4), ...
            'PaperPosition', [0, 0, pos(3:4)]);
        print(fig, filepath, '-dsvg');
    end
end

function export_fig_png(fig, filepath, dpi)
    try
        exportgraphics(fig, filepath, 'Resolution', dpi);
    catch
        print(fig, filepath, '-dpng', sprintf('-r%d', dpi));
    end
end
