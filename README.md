# SkyScatter v0.1 (thử nghiệm)

Hook D3D9 cho FSX, vẽ lớp tán xạ khí quyển (Rayleigh + Mie, single scattering) lên bầu trời.

## Build
- Bắt buộc **x86 (32-bit)**. Chạy `build.bat` trong "x86 Native Tools Command Prompt" (MSVC), hoặc dùng lệnh MinGW trong file.
- Cần `d3d9.h` (Windows SDK). Không cần DX SDK; `d3dx9_xx.dll` được nạp lúc chạy (có sẵn cùng DirectX 9.0c của FSX).

## Cài
1. Chép `skyscatter.dll` + `skyscatter.ini` vào một thư mục, ví dụ `C:\FSX\SkyScatter\`.
2. Thêm vào `%APPDATA%\Microsoft\Flight Simulator X\DLL.XML`, trong `<SimBase.Document>`:
```xml
<Launch.Addon>
  <Name>SkyScatter</Name>
  <Disabled>False</Disabled>
  <ManualLoad>False</ManualLoad>
  <Path>C:\FSX\SkyScatter\skyscatter.dll</Path>
</Launch.Addon>
```
3. Khởi động FSX, chọn Yes khi hỏi tin cậy DLL. Kiểm tra `skyscatter.log` cạnh DLL.

## Phím nóng (giữ Ctrl+Shift)
- F10: bật/tắt
- F11: đổi mask_mode (0 debug toàn màn, 1 trên chân trời, 2 trên chân trời + pixel xanh)
- Up/Down: độ cao mặt trời; Left/Right: phương vị
- PgUp/PgDn: strength
- F12: ghi thông số hiện tại vào log

## Bước hiệu chỉnh đầu tiên
1. Đặt `mask_mode=0`: nếu cả màn hình đổi màu thì hook + shader chạy.
2. Xem `skyscatter.log`, dòng `VIEW`/`PROJ`: xác nhận có ma trận phối cảnh hợp lý. Nếu không có dòng nào, FSX không dùng `SetTransform` cho cảnh 3D → cần hook `SetVertexShaderConstantF`.
3. Quay nhìn lên trời: gradient phải cố định theo thế giới. Nếu bị ngược/lệch, thử `world_up_z=1`.
4. Chuyển `mask_mode=2`.

## Giới hạn đã biết
- Không có depth → mask bầu trời là heuristic (độ cao tia nhìn + màu xanh). Núi/vật thể xanh nhạt có thể bị nhuộm.
- Chưa nối SimConnect: vị trí mặt trời đặt tay. Bước tiếp theo: đọc giờ ZULU + lat/lon → tính sun elev/azim.
- Nhiều camera (gauge, gương) có thể ghi đè ma trận VIEW cuối khung hình.
- Có thể xung đột ENVTEX/REX/ReShade.
