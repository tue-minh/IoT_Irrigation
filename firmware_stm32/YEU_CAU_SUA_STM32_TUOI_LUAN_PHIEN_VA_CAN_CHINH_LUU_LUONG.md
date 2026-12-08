# Yêu cầu sửa STM32: tưới luân phiên và căn chỉnh lưu lượng từng vòi

Ngày lập: **18/11/2026**. Trạng thái: **tài liệu yêu cầu để triển khai firmware**; chưa sửa, build, nạp firmware hay thay cấu hình thiết bị trong lượt lập tài liệu này.

## 1. Yêu cầu đã thống nhất

1. Trong chế độ **AUTO**, tại một thời điểm chỉ được mở **một van hàng**.
2. Các hàng cần tưới được phục vụ luân phiên **A → B → C → A…**; bỏ qua hàng không có nhu cầu hoặc đang chờ ngấm.
3. Thời gian tối đa của mỗi lượt **chỉnh được trên web**, dùng chung cho ba hàng, mặc định **5 phút**.
4. Hết lượt thì nhường sang hàng tiếp theo. Hàng chưa đủ giữ nguyên tiến độ và tiếp tục ở lượt sau.
5. Hàng đủ yêu cầu trước khi hết lượt thì dừng sớm và nhường lượt ngay.
6. Do áp lực phân bố không đều, **lưu lượng thực tế của từng vòi có thể khác nhau, kể cả trong cùng một hàng**. Người vận hành đo riêng rồi **nhập lưu lượng đã đo của từng vòi**: `A-1`…`A-4`, `B-1`…`B-4`, `C-1`…`C-4`; hệ thống gửi xuống STM32 và lưu để dùng lại sau mất điện.
7. STM32 tính lượng nước từ **lưu lượng từng vòi đã hiệu chuẩn × thời gian thực sự tưới**.

**Calib trong yêu cầu này là đo và khai báo lưu lượng thực tế của từng vòi.** Hệ thống không giả định các vòi cùng lưu lượng, không lấy trung bình của hàng gán lại cho từng vòi. Việc nhập thông số không tự làm áp lực hoặc dòng chảy các vòi bằng nhau.

Đây là lượng nước **ước tính theo hiệu chuẩn**, không phải số đo liên tục từ cảm biến lưu lượng. Mỗi hàng hiện có một van chung cho bốn vòi: mỗi vòi dùng hệ số tính riêng, còn việc mở/đóng vẫn theo van hàng.

## 2. Nguồn cần sửa và tình trạng hiện tại

Đối chiếu nguồn `firmware_stm32/`, đang khai báo STM32F401CCU6 + EC600N. Khi triển khai phải xác định đúng project và bo đang sử dụng; **không dùng bản F407 đã được xác định là firmware sai làm căn cứ**.

| Vị trí | Hiện trạng / phần phải sửa |
|---|---|
| `firmware_stm32/Core/Inc/irrigation_ctrl.h` | Thêm thời gian lượt, mảng lưu lượng 3×4, trạng thái hàng chờ và bộ đếm đợt. |
| `firmware_stm32/Core/Src/irrigation_ctrl.c` — `irrigation_step_physics()` | AUTO hiện xét và mở các hàng độc lập; chuyển sang phát sinh nhu cầu rồi giao một bộ điều phối duy nhất quyết định van. Bỏ hằng số `1.8f` L/phút khi tích lũy nước. |
| Cùng file — `irrigation_handle_config()` | Chưa nhận `potDripRateLph` và thời gian lượt mới; bổ sung parse, kiểm tra toàn bộ vào vùng tạm rồi áp dụng nhất quán. |
| Cùng file — `irrigation_set_row_valve()`, `irrigation_set_pump()`, `irrigation_set_state()`, `irrigation_apply_state()` | Rà mọi đường điều khiển để không vượt qua điều kiện một van trong AUTO; đồng nhất lưu lượng tính từ hiệu chuẩn thay cho `manualFlowLpm` giả định. |
| Cùng file — `irrigation_handle_command()` | Xử lý lệnh thủ công, chuyển AUTO/MANUAL, E-STOP và reset mà không làm bộ điều phối mất kiểm soát đầu ra. |
| Cùng file — `irrigation_build_telemetry_json()` | Báo đúng van, lượng nước, lưu lượng và tiến độ luân phiên; đủ độ chính xác số thập phân. |
| `firmware_stm32/Core/Src/main.c` và driver EC600N | Có `json_buf[512]` ở đường nhận MQTT; kiểm tra toàn tuyến để gói đủ lịch và 12 vòi không bị cắt/bỏ. |
| Module lưu cấu hình của project thực tế | Bổ sung lưu/đọc thời gian lượt và hiệu chuẩn, kiểm tra toàn vẹn, phục hồi khi mất điện giữa lúc ghi. |

Web đã có trường `potDripRateLph` trong `web-hmi/src/types.ts`. Backend có đường gửi object cấu hình lên MQTT QoS 1, retain. Điều này **chưa xác nhận STM32 đã nhận, lưu và sử dụng hiệu chuẩn**. Khi triển khai, rà soát luồng nhập/gửi 12 lưu lượng hiện có và bổ sung xác nhận từ thiết bị; trường thời gian luân phiên cần tích hợp thêm ở web/API.

Tài liệu liên quan:

- [Hợp đồng MQTT hiện có](README_FIRMWARE_MQTT.md).
- [Lịch tưới hàng A, 1–24 mốc mỗi ngày](HUONG_DAN_SUA_FIRMWARE_STM32_LICH_TUOI_HANG_A.md).
- [Nhận, lưu và tính lượng nước từ 12 vòi](HUONG_DAN_FIRMWARE_LUU_LUONG_12_VOI.md).

Tài liệu này bổ sung quy tắc luân phiên: trong AUTO không thực hiện ca mở đồng thời hai hàng được nêu ở tài liệu lưu lượng cũ. Phép tính từng hàng vẫn phải đúng với mọi trạng thái đầu ra được phép của chế độ thủ công.

## 3. Phân biệt lượt, đợt và thời gian chờ

| Khái niệm | Ý nghĩa |
|---|---|
| **Lượt** | Một lần được cấp quyền tưới liên tục, tối đa bằng thời gian luân phiên. |
| **Đợt** | Toàn bộ nhu cầu tưới của một hàng, có thể gồm nhiều lượt. |
| **Chờ lượt** | Hàng còn thiếu nhưng van đang đóng vì hàng khác được tưới. Không tăng thời gian tưới hoặc số lít. |
| **Chờ ngấm** | Khoảng nghỉ `soakSeconds` của B/C sau khi kết thúc một đợt. Khác với chờ lượt. |

Ví dụ cả A/B/C cần tưới, thời gian lượt là 5 phút:

| Khoảng thời gian minh họa | Van mở |
|---|---|
| 00:00–05:00 | A |
| 05:00–10:00 | B |
| 10:00–15:00 | C |
| 15:00–20:00 | A nếu còn thiếu |
| Tiếp theo | Tiếp tục các hàng còn cần tưới |

Các mốc trên là thời gian tương đối; thời gian chuyển van làm tổng thời gian thực dài hơn. Nếu A hoàn thành sau 2 phút thì B bắt đầu sau khi A dừng và chuyển van xong, không chờ hết mốc 5 phút.

Nếu chỉ còn một hàng có nhu cầu và hàng đó không bị chặn, cho phép tiếp tục tưới qua ranh giới lượt; chỉ đặt lại bộ đếm lượt. Không đóng/mở van vô ích. Khi hàng khác phát sinh nhu cầu, phục vụ ở lần chuyển lượt kế tiếp.

## 4. Cấu hình nhận từ web/MQTT

### 4.1. Tên trường và đơn vị

Tên **`autoSliceSeconds` là đề xuất mới trong tài liệu này**, cần triển khai đồng bộ web, API và STM32; chưa có trong giao thức đang chạy.

| Trường | Quy định |
|---|---|
| `autoSliceSeconds` | Số giây tối đa mỗi lượt; mặc định `300`. Đề xuất miền `60..3600`, số nguyên. Web có thể nhập phút rồi nhân 60 trước khi gửi. Miền này là lựa chọn triển khai đề xuất, không phải giới hạn đã đo của hệ thống. |
| `potDripRateLph` | Giữ tên đang có. Object đủ 12 mã vòi, giá trị L/h; dùng miền `0.1..20` để tương thích giao diện hiện tại. |
| `targetL[3]` | Mục tiêu/giới hạn thể tích của **cả hàng trong một đợt**, cộng dồn qua mọi lượt; không phải số lít mỗi vòi hoặc mỗi lượt. |
| `row1DurationSec` | Tổng thời gian thực sự tưới cần đạt của một đợt A khi chọn chế độ thời lượng. |
| `maxSeconds[3]` | Giới hạn an toàn tổng thời gian thực sự tưới trong một đợt; không đặt lại khi đổi lượt. |
| `soakSeconds[2]` | Thời gian chờ ngấm của B/C sau đợt; không bắt đầu lại chỉ vì hết một lượt. |

Nếu cần nới miền dữ liệu, sửa kiểm tra ở các phía cùng lúc. Không ép kiểu số âm sang `uint16_t` trước khi kiểm tra.

### 4.2. Payload minh họa

Topic: `iot/devices/{device_id}/config`. Object trực tiếp, không bọc thêm `config`.

```json
{
  "autoSliceSeconds": 300,
  "potDripRateLph": {
    "A-1": 2.0, "A-2": 1.8, "A-3": 2.1, "A-4": 1.9,
    "B-1": 2.0, "B-2": 2.0, "B-3": 1.9, "B-4": 2.1,
    "C-1": 1.8, "C-2": 2.0, "C-3": 2.2, "C-4": 2.0
  }
}
```

Đây chỉ là phần cấu hình mới/liên quan; khi gửi cấu hình đầy đủ phải giữ lịch, ngưỡng ẩm và các trường đang có. Các lưu lượng ví dụ không phải số đo của trạm.

### 4.3. Kiểm tra và áp dụng

- Parse cấu hình vào bản sao tạm; chỉ commit khi toàn bộ trường có trong bản cập nhật hợp lệ. Không áp dụng được nửa gói rồi báo lỗi.
- Khi có `potDripRateLph`, phải đủ đúng 12 mã, số hữu hạn trong miền. Từ chối thiếu mã, mã lặp, mã lạ, chuỗi, `null`, NaN/Infinity và JSON không hợp lệ. Không tự điền mặc định cho mã bị thiếu.
- Khi không có trường mới, giữ giá trị hợp lệ đã lưu. Nếu chưa từng có `autoSliceSeconds`, dùng mặc định 300 giây; không quay lại cách AUTO mở nhiều van.
- Đổi thời gian lượt khi đang tưới: áp dụng từ **lượt kế tiếp**; không đặt lại bộ đếm đợt và không kéo dài lượt hiện tại do nhận lặp retain.
- Đổi lưu lượng: chốt phần nước đến thời điểm chuyển bằng hệ số cũ, phần sau dùng hệ số mới. Không tính lại nước đã tưới trong quá khứ.
- Cấu hình được nhận lại không được tự mở van, tạo thêm đợt, reset tiến độ hoặc ghi Flash lại nếu dữ liệu không đổi.
- Nếu chưa có hiệu chuẩn hợp lệ, báo `chưa hiệu chuẩn`; không dùng số lít giả định để tuyên bố đã đủ thể tích. Khóa đợt dừng theo thể tích của hàng chưa có dữ liệu hợp lệ và báo nguyên nhân. Chỉ cho chạy theo thời gian trong chế độ vận hành có giới hạn rõ ràng.

Đối với mục tiêu, thời lượng, ngưỡng và giới hạn của một đợt, đề xuất chụp cấu hình lúc tạo đợt; thay đổi thông thường có hiệu lực từ đợt tiếp theo. E-STOP, bồn cạn và lỗi an toàn luôn có hiệu lực ngay. Nếu thiết kế thực tế dùng chính sách khác, phải ghi rõ và kiểm thử, tránh thay mục tiêu âm thầm giữa các lượt.

## 5. Bộ điều phối AUTO trên STM32

### 5.1. Trạng thái nội bộ đề xuất

```c
typedef struct {
    bool pending;              // Nhu cầu đang tồn tại, kể cả lúc chờ lượt
    float cycle_l;             // Lít của toàn đợt, không reset khi nhường lượt
    uint64_t active_ms;        // Thời gian bơm + van thực sự hoạt động của đợt
    uint32_t soak_remaining_ms;
    // Thêm snapshot mục tiêu, giới hạn và định danh đợt nếu cần
} row_job_t;

typedef struct {
    int8_t active_row;         // -1: không hàng nào; 0..2: A/B/C
    uint8_t next_row;          // Vị trí bắt đầu tìm hàng kế tiếp
    uint32_t slice_active_ms;
    uint32_t slice_limit_ms;   // Chụp từ autoSliceSeconds khi bắt đầu lượt
} auto_scheduler_t;
```

Tách bộ đếm đợt khỏi `daily_l`. Không dùng `daily_l - start_l` để dừng đợt vì reset nước hoặc đổi ngày có thể làm sai kết quả.

### 5.2. Tạo và giữ nhu cầu

- **A:** đúng một mốc lịch hợp lệ thì tạo một đợt hoặc đưa A vào hàng chờ nếu B/C đang tưới. Ghi nhận mốc đã xử lý ngay khi tạo nhu cầu, không đợi đến lúc van A được mở; tránh tạo lại mỗi vòng trong cùng phút.
- Nếu A đã có đợt đang chờ/chạy, mốc lịch A tiếp theo không tạo hàng đợi vô hạn: đề xuất bỏ qua mốc chồng lấn và log rõ. Không tự cộng thêm mục tiêu của mốc mới vào đợt cũ.
- Không tưới bù các lịch đã trôi qua khi thiết bị tắt hoặc AUTO bị chặn bởi lỗi. Việc xếp A chờ một hàng khác đang tưới là chính sách mới cho tranh lượt bình thường, không phải tưới bù mọi lịch bị bỏ.
- **B/C:** giá trị ẩm hợp lệ dưới ngưỡng thấp thì tạo nhu cầu. Giữ nhu cầu qua các lượt, kể cả khi độ ẩm tăng lên vùng giữa ngưỡng thấp và cao; chỉ kết thúc theo điều kiện dừng. Không yêu cầu lại `ẩm < low` ở mỗi lần lấy lượt.
- Giữ công thức hiệu chỉnh theo vi khí hậu VPD của C trong nguồn hiện có; VPD là độ thiếu hụt áp suất hơi nước. Dùng ngưỡng/mục tiêu hiệu dụng nhất quán của đợt.
- Nếu đang chờ mà B/C đã đạt ngưỡng ẩm dừng, kết thúc nhu cầu mà không cần mở van để kiểm tra.
- Kết thúc đợt B/C thì bắt đầu chờ ngấm. Hết ngấm mới đánh giá tạo đợt mới. Nếu thời gian ngấm dài hơn một vòng A/B/C, tiếp tục bỏ qua hàng chưa hết ngấm.
- Cảm biến không hợp lệ, quá cũ hoặc mất dữ liệu không được diễn giải thành đất khô để tự tạo nhu cầu; ghi nhận tình trạng và áp dụng chính sách lỗi cảm biến của project.

### 5.3. Điều kiện kết thúc một đợt

| Hàng | Đủ yêu cầu / dừng bình thường | Giới hạn an toàn |
|---|---|---|
| A — thời lượng | `active_ms >= row1DurationSec × 1000` | `maxSeconds[A]` nếu bật giới hạn |
| A — thể tích | `cycle_l >= targetL[A]` | `maxSeconds[A]` nếu bật giới hạn |
| B | Đạt ngưỡng ẩm cao **hoặc** đạt `targetL[B]` | `maxSeconds[B]` nếu bật giới hạn |
| C | Đạt ngưỡng ẩm cao hiệu dụng **hoặc** đạt thể tích hiệu dụng sau hiệu chỉnh VPD | `maxSeconds[C]` nếu bật giới hạn |

Hết thời gian một lượt **không phải hoàn thành đợt**, không phát sự kiện đạt mục tiêu. Đạt giới hạn an toàn phải có lý do riêng; không ghi là đã tưới đủ nếu mục tiêu chưa đạt.

### 5.4. Trình tự mỗi bước xử lý

```text
1. Chốt thời gian và lượng nước của trạng thái đầu ra cũ đến hiện tại.
2. Xử lý E-STOP, bồn cạn, lỗi và chuyển chế độ trước nhu cầu AUTO.
3. Cập nhật thời gian ngấm, cảm biến, các mốc lịch và nhu cầu từng hàng.
4. Nếu hàng đang chạy đã đủ hoặc bị chặn: dừng và kết thúc đợt phù hợp.
5. Nếu hết lượt: giữ tiến độ; nhường cho hàng hợp lệ kế tiếp.
6. Nếu không có hàng đang chạy: tìm từ next_row, bỏ qua hàng không đủ điều kiện.
7. Chuyển đầu ra qua bộ trạng thái chuyển van; bắt đầu lượt mới khi tưới thực sự.
8. Gửi trạng thái/sự kiện theo cơ chế hiện có.
```

Không dùng `HAL_Delay()` kéo dài 3/5/10 phút để tạo lượt. Dùng bộ đếm đơn điệu, xử lý tràn tick bằng phép trừ không dấu phù hợp. RTC chỉ phục vụ lịch và ngày; thay đổi giờ RTC không làm tăng/giảm thời gian tưới đã chạy.

## 6. Chuyển van, lệnh thủ công và lỗi

Trình tự chuyển hàng:

```text
Chốt tích lũy → tắt bơm → chờ dừng bơm theo phần cứng
→ đóng van cũ → mở van mới → chờ van mở theo phần cứng → bật bơm
```

- Luôn giữ `số van mở <= 1` trong AUTO, kể cả lúc chuyển hàng. Chỉ cho bật bơm khi đúng một van được cấp quyền và các điều kiện an toàn hợp lệ.
- Thời gian chờ cơ khí chọn theo bơm/van thực tế; triển khai bằng trạng thái và deadline, vẫn xử lý được E-STOP/MQTT trong lúc chờ. Không tự mặc định thời gian đóng/mở van bằng 0 khi chưa kiểm tra.
- Đầu ra bơm/van phải có một nơi quản lý. Nhánh lịch, nhánh ẩm và callback MQTT không tự bật van song song với bộ điều phối.
- Lệnh mở van thủ công trong AUTO phải bị từ chối với lý do hoặc yêu cầu chuyển MANUAL trước; không âm thầm chen vào lượt. MANUAL → AUTO: tắt bơm, đóng mọi van rồi mới giao quyền cho bộ điều phối.
- AUTO → MANUAL: dừng đầu ra AUTO, hủy các nhu cầu và log phần đã tưới; không tự khôi phục đợt cũ khi quay lại AUTO. Đây là chính sách triển khai đề xuất để tránh tưới lại ngoài dự kiến.
- E-STOP/lỗi bồn cạn: dừng ngay, hủy hoặc khóa nhu cầu theo chính sách lỗi đã ghi nhận; không tự chạy tiếp đợt bị ngắt chỉ vì mạng kết nối lại. Chỉ đánh giá nhu cầu mới sau khi điều kiện lỗi được xử lý theo cơ chế vận hành của project.
- Khởi động lại: đầu ra về trạng thái an toàn, nạp cấu hình nhưng không tự khôi phục van đang mở từ RAM cũ. Phải công bố rõ có phục hồi tiến độ đợt hay không; bản triển khai ban đầu đề xuất không phục hồi đợt dang dở.

## 7. Chức năng căn chỉnh lưu lượng từng vòi

### 7.1. Đo riêng rồi nhập thông số vào hệ thống

```text
Đo thực tế từng vòi khi hàng tương ứng đang tưới ổn định
→ tính lưu lượng riêng của từng vòi, đơn vị L/h
→ nhập 12 giá trị vào đúng ô A-1…C-4 trên hệ thống
→ xem lại bảng thông số
→ Lưu & Gửi thông số
→ STM32 kiểm tra, áp dụng và lưu bền vững
→ xác nhận lại giá trị đã áp dụng/lưu
```

Chức năng nhập liệu chính là **12 ô lưu lượng L/h độc lập**, có nhãn vòi rõ ràng, cho phép sửa từng ô. Khi gửi, gửi đủ bộ 12 giá trị theo `potDripRateLph`. Nếu chỉ sửa một vòi, các vòi còn lại giữ giá trị đã lưu; không đồng loạt thay bằng giá trị của vòi vừa sửa.

Ví dụ bốn vòi cùng hàng A đã đo được:

| Vòi | Lưu lượng nhập | Lượng nước ước tính sau 5 phút cùng mở van A |
|---|---:|---:|
| A-1 | 1.2 L/h | 0.100000 L |
| A-2 | 1.8 L/h | 0.150000 L |
| A-3 | 2.4 L/h | 0.200000 L |
| A-4 | 3.0 L/h | 0.250000 L |
| **Tổng hàng A** | **8.4 L/h** | **0.700000 L** |

Các số trên là ví dụ. STM32 phải giữ bốn hệ số riêng và cộng tổng để tính hàng A. Nếu cần hiển thị nước từng chậu, dùng chính hệ số của vòi đó; không chia đều tổng 0.7 L thành bốn phần. `targetL[A]` vẫn là mục tiêu của cả hàng theo hợp đồng hiện có; chưa bổ sung chức năng dừng riêng từng vòi vì phần cứng dùng van chung.

Có thể hứng đồng thời bốn vòi bằng bốn bình hoặc đo lần lượt; các vòi còn lại phải giữ trạng thái làm việc bình thường để áp lực gần với lúc tưới một hàng. Không bịt các vòi còn lại chỉ để đo một vòi. Dùng chế độ điều khiển đang có khi tiến hành phép đo, theo dõi việc chạy bơm và dừng sau khi đo xong.

Yêu cầu này không bắt buộc thêm chế độ tự chạy calib, lệnh chạy thử mới hoặc bộ nhập mL/giây trên web. Công thức bên dưới phục vụ người đo quy đổi sang L/h trước khi nhập; có thể bổ sung tiện ích tính sau nếu cần. **Nhận hoặc lưu thông số lưu lượng không được tự kích bơm/van.**

### 7.2. Công thức căn chỉnh

```text
q_L_h = V_mL × 3.6 / t_s
```

Ví dụ hứng `100 mL` trong `180 giây`: `100 × 3.6 / 180 = 2.0 L/h`.

- Khi quy đổi số đo, thời gian đo phải lớn hơn 0; thể tích phải dương và số liệu phải hữu hạn. Giá trị L/h nhập vào hệ thống phải nằm trong miền cho phép.
- Không tính thời gian chờ dòng ổn định vào thời gian hứng đo. Lấy thời gian đo thực tế, không mặc nhiên dùng toàn bộ thời gian van mở.
- Nếu đo nhiều lần cùng điều kiện, dùng `tổng V_mL × 3.6 / tổng t_s` để có giá trị đại diện; lưu ghi chú số đo khi bàn giao.
- Nếu không có nước, xử lý nguyên nhân; không lưu 0 L/h như một hiệu chuẩn hợp lệ để che lỗi.
- Căn chỉnh trong điều kiện **chỉ một hàng mở** giống AUTO mới. Một hệ số riêng mỗi vòi phản ánh lưu lượng tại điều kiện áp lực đã đo. Khi đổi bơm, áp lực, đường ống hoặc vòi, đo lại; một giá trị cố định không tự bù được áp lực thay đổi theo thời gian.
- Kiểm tra đúng nhãn `A-1`…`C-4`; hệ thống không có cảm biến riêng để tự xác định lưu lượng thực từng vòi.

## 8. Tính nước và lưu lượng sau căn chỉnh

Với hàng `r`, vòi `j`, chỉ tích lũy khi bơm bật và van hàng đó thực sự được điều khiển mở:

```text
dV_vòi_L = potRateLph[r][j] × dt_s / 3600
dV_hàng_L = tổng dV_vòi_L của 4 vòi
flow_lpm = tổng potRateLph[r][j] / 60
cycle_l[r] += dV_hàng_L
daily_l[r] += dV_hàng_L
active_ms[r] += dt_ms
```

Hàng đang chờ lượt, bơm tắt hoặc van đóng: `flow_lpm = 0`, không tăng lít/thời gian tưới. Chờ ngấm dùng thời gian trôi thực, không dùng bộ đếm thời gian tưới.

Ví dụ bốn vòi đều 2 L/h:

| Thời gian tưới thực | Mỗi vòi | Cả hàng |
|---|---:|---:|
| 60 giây | 0.033333 L | 0.133333 L |
| Một lượt 5 phút | 0.166667 L | 0.666667 L |
| Ba lượt 5 phút | 0.500000 L | 2.000000 L |

Như vậy mục tiêu cả hàng 2 L cần tổng khoảng 15 phút tưới thực trong ví dụ này, được chia thành ba lượt. Thời gian chờ B/C không làm tăng nước của A. Dữ liệu ví dụ không thay cho hiệu chuẩn thực tế.

- Dùng số thực có phần lẻ trong bộ tích lũy, chỉ làm tròn lúc xuất/hiển thị. Thống nhất độ chính xác telemetry, đề xuất ít nhất 4 chữ số thập phân cho lít và lưu lượng nhỏ.
- Chốt phần tích lũy trước mọi thay đổi đầu ra hoặc hiệu chuẩn để không lấy trạng thái mới tính ngược cho khoảng cũ. Nếu dùng float, kiểm tra sai số cộng dồn; có thể dùng bộ tích lũy độ chính xác cao hơn hoặc đơn vị nguyên nhỏ phù hợp.
- `reset_water` và đổi ngày UTC+7 chỉ tác động bộ đếm ngày theo hợp đồng hiện có, không xóa `cycle_l`/`active_ms` của đợt đang chạy.
- Khoảng tính vắt qua nửa đêm phải phân bổ đúng hai ngày. RTC đồng bộ lại không tạo thêm thời gian tưới. Không gán sẵn lượng nước demo khi khởi động.
- Dùng cùng hiệu chuẩn khi tính nước AUTO và MANUAL. Rà tất cả chỗ dùng `1.8f`, `manualFlowLpm` và format làm tròn để không còn hai cách tính mâu thuẫn.
- Tắc vòi hoặc mất nước thật không thể được xác nhận chỉ bằng công thức trên. Nếu có cảm biến dòng thật, giữ nguồn đo và nguồn ước tính rõ ràng; không suy ra lỗi mất dòng từ chính giá trị lưu lượng giả định.

## 9. Lưu bền vững và xác nhận về web

Lưu tối thiểu `autoSliceSeconds`, đủ 12 giá trị L/h, phiên bản định dạng, số phiên bản cấu hình và thông tin kiểm tra toàn vẹn. Áp dụng cơ chế hai bản/nhật ký hoặc cơ chế tương đương của project để khi mất điện giữa lúc ghi vẫn khôi phục được một bản hợp lệ.

Vùng Flash phải đúng MCU, không đè chương trình, bootloader hoặc vùng khác. Ghi khi cấu hình đổi; không ghi theo mỗi tick hoặc mỗi lần nhận retain. Kiểm tra thời gian xóa/ghi Flash có làm chậm xử lý đầu ra hay không; chỉ xác nhận **đã lưu** sau khi ghi và đọc kiểm tra thành công. Khi lỗi lưu, báo riêng tình trạng đã áp dụng trong RAM và chưa lưu được.

Giữ telemetry hiện có (`rows[].valve`, `daily_l`, `flow_lpm`, `mode`, trạng thái bơm). Đề xuất bổ sung dữ liệu tiến độ sau khi cập nhật schema backend/web:

- Hàng đang tưới và danh sách hàng chờ.
- Thời gian lượt đang áp dụng và thời gian còn lại.
- Lít/thời gian đã tưới của từng đợt, lý do kết thúc hoặc bị chặn.
- Phiên bản cấu hình đã nhận, đã áp dụng, đã lưu; thời gian lượt và 12 lưu lượng đọc lại từ thiết bị.
- Trạng thái hiệu chuẩn hợp lệ và nguồn số lít là `ước tính theo hiệu chuẩn`.

Các trường/sự kiện mới là **phần phải triển khai thêm**, không mặc định backend hiện lưu và chuyển tiếp được. Nếu thêm `waiting` vào `mode`, phải sửa cả kiểu `RowMode`, parser, schema và giao diện; cũng có thể giữ enum cũ và đưa hàng chờ vào khối tiến độ riêng.

Phân biệt sự kiện **nhường lượt**, **hoàn thành đợt**, **đạt giới hạn an toàn** và **hủy do lỗi**. MQTT publish thành công hoặc API lưu cấu hình thành công chưa chứng minh STM32 đã áp dụng/lưu, và trạng thái đầu ra báo lên chưa chứng minh lượng nước thật đã chảy.

## 10. Thứ tự triển khai đề nghị

1. Chốt đúng project/bo và ánh xạ vòi, đối chiếu các đường điều khiển hiện có.
2. Thêm cấu hình, parser chặt chẽ, lưu bền vững và xác nhận đọc lại.
3. Tách tích lũy nước/thời gian khỏi logic mở van; thay lưu lượng cố định bằng 12 giá trị L/h.
4. Chuyển các nhánh A/B/C sang tạo nhu cầu; viết bộ điều phối và trình tự chuyển van không chặn.
5. Tích hợp chờ ngấm, lịch A khi chờ, lỗi, reset và chuyển chế độ.
6. Rà luồng nhập 12 giá trị L/h đã đo trên web; bảo đảm gửi đúng từng mã và hiển thị xác nhận áp dụng/lưu từ STM32.
7. Cập nhật web/API cho thời gian lượt và tiến độ; giữ tương thích cấu hình cũ.
8. Kiểm thử trên máy, build đúng MCU, thử trên bo với đầu ra được kiểm soát rồi hứng đo thực tế.

## 11. Các ca kiểm tra nghiệm thu

| Ca kiểm tra | Kết quả cần đạt |
|---|---|
| A/B/C cùng có nhu cầu, lượt 300 giây | A → B → C; không có thời điểm AUTO mở hai van. |
| Đổi thời gian lượt thành 180 giây | Giá trị được lưu/đọc lại; các lượt mới dùng 180 giây. |
| Đổi thời gian giữa lượt và nhận lại retain | Lượt hiện tại không bị kéo dài/reset; lượt sau dùng giá trị mới. |
| A đủ sau 120 giây với lượt 300 giây | Dừng A sớm, chuyển hàng kế tiếp ngay sau trình tự chuyển van. |
| A đủ sau ba lượt 5 phút | Tiến độ cộng dồn đủ 15 phút; không đặt lại mục tiêu mỗi lượt. |
| Một hàng hoàn thành / chỉ một hàng còn nhu cầu | Bỏ qua hàng đã đủ; hàng duy nhất tiếp tục mà không đóng/mở vô ích. |
| B/C đang chờ, ẩm nằm giữa low và high | Giữ nhu cầu cũ, không bỏ chỉ vì không còn dưới low. |
| B/C đang chờ đạt ngưỡng dừng | Kết thúc nhu cầu, không mở van lại. |
| Hết lượt B/C nhưng chưa đủ | Vào chờ lượt, không tự bắt đầu `soakSeconds`. |
| B/C hoàn thành, thời gian ngấm dài | Bỏ qua tới khi hết ngấm rồi mới đánh giá đợt mới. |
| A đến lịch khi B đang tưới | A chờ, không mở đồng thời, không tạo lại nhu cầu trong cùng phút. |
| Mốc A mới trong khi đợt A cũ còn chạy/chờ | Không nhân đôi nhu cầu; log mốc chồng lấn theo chính sách đã chọn. |
| Đạt `maxSeconds` qua nhiều lượt | Dừng theo tổng thời gian tưới của đợt, báo giới hạn an toàn. |
| Lệnh mở van thủ công khi AUTO | Không vượt qua bộ điều phối; từ chối/yêu cầu chuyển MANUAL. |
| E-STOP/bồn cạn ở mọi giai đoạn chuyển van | Bơm dừng và đầu ra về trạng thái an toàn; không tự chạy lại do reconnect. |
| Hứng 100 mL/180 giây, nhập kết quả 2.0 L/h | Hệ thống giữ 2.0 L/h đúng mã vòi, STM32 đọc lại đúng giá trị. |
| A có các vòi 1.2/1.8/2.4/3.0 L/h, tưới 5 phút | Từng vòi lần lượt 0.10/0.15/0.20/0.25 L; tổng hàng 0.70 L, không chia đều. |
| Chỉ sửa A-2 rồi gửi lại đủ bộ | 11 vòi còn lại giữ đúng giá trị; không ghi đè cùng một hệ số cho cả hàng. |
| Gửi 12 lưu lượng khác nhau | Ánh xạ và tổng từng hàng đúng; đọc lại đúng đủ 12 giá trị. |
| 4 vòi 2 L/h, tưới 60 giây | Cả hàng khoảng 0.133333 L; mỗi vòi khoảng 0.033333 L. |
| Nhiều bước nhỏ so với một khoảng tương đương | Lít tích lũy tương đương trong sai số số học đã công bố. |
| Bơm tắt/van đóng/chờ lượt | Không tăng lít hoặc thời gian tưới của hàng đó. |
| Đổi lưu lượng giữa đợt | Phần cũ giữ hệ số cũ; phần mới dùng hệ số mới; không reset tiến độ. |
| Qua 00:00, `reset_water`, đồng bộ RTC, tràn tick | Bộ đếm đợt liên tục; bộ đếm ngày và thời lượng đúng. |
| Cấu hình đủ 24 lịch và 12 vòi | Không bị cắt ở UART/modem/MQTT/parser; kiểm tra đầy đủ cả gói. |
| Thiếu mã, mã lặp, sai kiểu, số ngoài miền | Từ chối toàn bản cập nhật, giữ bản hợp lệ cũ, báo lý do. |
| Mất điện giữa lưu / khởi động lại không mạng | Khôi phục cấu hình hợp lệ; đầu ra không tự mở; công bố việc đợt dang dở bị hủy. |
| Hứng đo đối chứng sau hiệu chuẩn | Ghi lượng ước tính, lượng thật, sai số, thời gian và điều kiện áp lực. |

Không dùng nguyên script thử có kết nối MQTT thật để chạy các ca logic trên hệ thống đang tưới. Dùng kiểm thử controller cô lập trước; ca phần cứng phải chỉ rõ thiết bị, firmware và đầu ra đang thử.

## 12. Kết quả người sửa cần bàn giao

- [ ] Nguồn sửa đúng project, danh sách file thay đổi và phiên bản/commit.
- [ ] Hợp đồng cấu hình/lệnh/telemetry đã cập nhật, đánh dấu rõ trường mới.
- [ ] Kết quả kiểm thử bộ điều phối, lưu cấu hình và phép tính 12 vòi trên máy.
- [ ] BIN/ELF build đúng MCU và hướng dẫn nạp/khôi phục.
- [ ] Kết quả trên bo: thứ tự van, thời gian lượt, E-STOP, bồn cạn, mất mạng, khởi động lại.
- [ ] Bảng đo hiệu chuẩn 12 vòi và phép hứng đo đối chứng, sai số thực tế.
- [ ] Nêu riêng phần đã xác nhận bằng mã/build, bằng bo và bằng nước thật; ghi rõ các phần còn chưa kiểm chứng.

Các ô trên là công việc cần nghiệm thu, chưa được đánh dấu hoàn thành bởi việc tạo tài liệu này.
