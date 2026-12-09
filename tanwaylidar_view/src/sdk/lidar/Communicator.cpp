#include "Communicator.h"
#include <iomanip>
#include <iostream>
namespace tanway {
Communicator::Communicator()
    : io_context_(), work_guard_(boost::asio::make_work_guard(io_context_)),
      socket_(io_context_) // 仅构造 socket，不立即 bind
{}
bool Communicator::Initialize(const std::string &local_ip, int local_send_port,
                              int local_receive_port,
                              const std::string &lidar_ip, int max_retries,
                              int retry_interval_ms) {
  boost::system::error_code ec;
  if (socket_.is_open()) {
    socket_.close(ec);
  }
  socket_.open(boost::asio::ip::udp::v4(), ec); // 显式重新打开
  // socket_.set_option(boost::asio::ip::udp::socket::reuse_address(true), ec);
  //  1. 尝试 bind
  boost::asio::ip::udp::endpoint bind_endpoint(
      boost::asio::ip::address::from_string(local_ip, ec), local_receive_port);

  if (ec) {
    PLOG(plog::error) << "Invalid local IP: " << local_ip
                      << ", error: " << ec.message();
    return false;
  }

  for (int i = 0; i < max_retries; ++i) {
    socket_.bind(bind_endpoint, ec);
    if (!ec)
      break; // 成功

    PLOG(plog::warning) << "Bind failed (" << ec.message() << "), retrying... ("
                        << i + 1 << "/" << max_retries << ")";
    std::this_thread::sleep_for(std::chrono::milliseconds(retry_interval_ms));
  }

  if (ec) {
    PLOG(plog::warning) << "Bind failed after retry " << max_retries
                        << " times";
    return false;
  }

  // 2. 设置雷达目标端点
  lidar_endpoint_ = boost::asio::ip::udp::endpoint(
      boost::asio::ip::address::from_string(lidar_ip, ec), local_send_port);

  if (ec) {
    PLOG(plog::error) << "Invalid lidar IP: " << lidar_ip
                      << ", error: " << ec.message();
    return false;
  }

  // 3. 启动 IO 线程
  try {
    io_thread_ = std::thread([this]() { io_context_.run(); });
  } catch (...) {
    PLOG(plog::error) << "Failed to start IO thread";
    return false;
  }

  PLOG(plog::info) << "Communicator initialized successfully";
  return true;
}

std::shared_ptr<Communicator>
Communicator::Create(const std::string &local_ip, int local_send_port,
                     int local_receive_port, const std::string &lidar_ip,
                     int max_retries, int retry_interval_ms) {

  // auto io_ctx = std::make_shared<boost::asio::io_context>();

  auto comm = std::shared_ptr<Communicator>(new Communicator());

  if (!comm->Initialize(local_ip, local_send_port, local_receive_port, lidar_ip,
                        max_retries, retry_interval_ms)) {
    PLOG(plog::error) << "Failed to initialize Communicator";
    return nullptr; // 初始化失败
  }

  return comm;
}
int Communicator::CheckAckResponse(const std::vector<uint8_t> &frame,
                                   const std::string &response) {
  if (response.size() < 36) {
    std::cerr << "Invalid ACK response length: " << response.size()
              << std::endl;
    return ERROR_ACK_WRONG_LENGTH;
  }

  // 检查包头
  bool is_valid_header = ((static_cast<unsigned char>(response[0]) == 0xFF) &&
                          (static_cast<unsigned char>(response[1]) == 0xAA));
  if (!is_valid_header) {
    std::cerr
        << "Error: Invalid packet header (expected FF AA), received: "
        << std::hex
        << static_cast<unsigned int>(static_cast<unsigned char>(response[0]))
        << " "
        << static_cast<unsigned int>(static_cast<unsigned char>(response[1]))
        << std::endl;
    return ERROR_ACK_WRONG_HEADRE;
  }

  // 检查请求帧类型
  unsigned char isACK = static_cast<unsigned char>(response[13]);
  if (isACK != 0x02) {
    std::cerr << "Error: Invalid ACK response, expected 0x02, received: "
              << std::hex << static_cast<unsigned int>(isACK) << std::endl;
    return ERROR_ACK_WRONG_DATATYPE;
  }
  // 检查主命令和子命令
  unsigned char mainCmd = static_cast<unsigned char>(frame[24]);
  unsigned char subCmd = static_cast<unsigned char>(frame[25]);
  unsigned char mainCmdACK = static_cast<unsigned char>(response[24]);
  unsigned char subCmdACK = static_cast<unsigned char>(response[25]);
  if (mainCmd != mainCmdACK) {
    std::cerr << "Error: ACK response main command mismatch, expected: "
              << std::hex << static_cast<unsigned int>(mainCmd)
              << ", received: " << static_cast<unsigned int>(mainCmdACK)
              << std::endl;
    return ERROR_ACK_WRONG_MAINCMD;
  }
  if (subCmd != subCmdACK) {
    std::cerr << "Error: ACK response sub command mismatch, expected: "
              << std::hex << static_cast<unsigned int>(subCmd)
              << ", received: " << static_cast<unsigned int>(subCmdACK)
              << std::endl;
    return ERROR_ACK_WRONG_SUBCMD;
  }

  // 检查状态
  unsigned char status = static_cast<unsigned char>(response[28]);
  if (status != 0x00) {
    std::cerr << "Error: ACK response status is not 0x00, received: "
              << std::hex << static_cast<unsigned int>(status) << std::endl;
    return ERROR_ACK_WRONG_STATUS;
  }
  return 1;
}
// 发送并等待ACK响应
void Communicator::SendAndWaitForAckAsync(const std::vector<uint8_t> &frame,
                                          std::function<void(bool)> callback,
                                          const std::string &description,
                                          int timeout_ms) {
  // 准备上下文对象
  struct AsyncContext : public std::enable_shared_from_this<AsyncContext> {
    std::weak_ptr<Communicator> weak_com;
    boost::asio::steady_timer timer;
    std::array<char, 1024> buffer;
    boost::asio::ip::udp::endpoint sender_endpoint;
    std::function<void(bool)> callback;

    AsyncContext(Communicator *com, boost::asio::io_context &io,
                 std::function<void(bool)> cb)
        : weak_com(com->shared_from_this()), timer(io), callback(cb) {}
  };

  auto ctx = std::make_shared<AsyncContext>(this, io_context_, callback);

  // 创建弱引用指针
  std::weak_ptr<Communicator> weak_self = shared_from_this();

  // 设置超时处理
  ctx->timer.expires_after(std::chrono::milliseconds(timeout_ms));
  ctx->timer.async_wait([weak_self, ctx](const boost::system::error_code &ec) {
    if (!ec) { // 超时触发（非手动取消）
      if (auto com = weak_self.lock()) {
        // std::cerr << "Timeout:  " << ec.message() << std::endl;
        std::cerr << "Timeout!" << std::endl;
        ctx->callback(false);
      }
    }
  });

  // 异步发送请求
  socket_.async_send_to(
      boost::asio::buffer(frame), lidar_endpoint_,
      [this, ctx, weak_self, frame](boost::system::error_code ec,
                                    std::size_t bytes_sent) {
        if (ec) {
          std::cerr << "Send error: " << ec.message() << std::endl;
          ctx->timer.cancel();
          ctx->callback(false);
          return;
        }

        // 启动异步接收
        // ctx->buffer.fill(0);
        socket_.async_receive_from(
            boost::asio::buffer(ctx->buffer), ctx->sender_endpoint,
            [ctx, weak_self, frame](boost::system::error_code ec,
                                    std::size_t bytes_received) {
              // std::cout << "Received " << bytes_received << " bytes." <<
              // std::endl;
              //  取消定时器
              ctx->timer.cancel();

              if (auto com = weak_self.lock()) {
                if (!ec) {
                  std::string response(ctx->buffer.data(), bytes_received);
                  //td::cout<<"Received  response from lidar: " <<ToHexString(response) << std::endl;

                  bool ack_ok = com->CheckAckResponse(frame, response);
                  ctx->callback(ack_ok);
                  return;
                }
              }
              ctx->callback(false);
            });
      });
}

// 发送并等待ACK响应
void Communicator::SendAndWaitForAckAsync(
    const std::vector<uint8_t> &frame,
    std::function<void(bool, const std::vector<uint8_t> &)> callback,
    const std::string &description, int timeout_ms, AckMode mode) {

  auto ctx = std::make_shared<AsyncContext>(this, io_context_, callback, mode);
  std::weak_ptr<Communicator> weak_self = shared_from_this();

  // 设置超时处理
  ctx->timer.expires_after(std::chrono::milliseconds(timeout_ms));
  ctx->timer.async_wait([weak_self, ctx](const boost::system::error_code &ec) {
    if (!ec) { // 超时触发（非手动取消）
      if (auto com = weak_self.lock()) {
        std::cerr << "Timeout!" << std::endl;
        ctx->callback(false, {});
      }
    }
  });

  // 异步发送请求
  socket_.async_send_to(
      boost::asio::buffer(frame), lidar_endpoint_,
      [this, ctx, weak_self, frame](boost::system::error_code ec,
                                    std::size_t bytes_sent) {
        if (ec) {
          std::cerr << "Send error: " << ec.message() << std::endl;
          ctx->timer.cancel();
          ctx->callback(false, {});
          return;
        }

        // 启动异步接收
        StartReceiveResponse(ctx, weak_self, frame);
      });
}

void Communicator::StartReceiveResponse(std::shared_ptr<AsyncContext> ctx,
                                        std::weak_ptr<Communicator> weak_self,
                                        const std::vector<uint8_t> &frame) {
  socket_.async_receive_from(
      boost::asio::buffer(ctx->buffer), ctx->sender_endpoint,
      [this, ctx, weak_self, frame](boost::system::error_code ec,
                                    std::size_t bytes_received) {
        if (ec) {
          ctx->timer.cancel();
          ctx->callback(false, {});
          return;
        }

        if (auto com = weak_self.lock()) {
          std::string response(ctx->buffer.data(), bytes_received);

          if (ctx->is_first_response) {
            // 第一次响应是雷达的ACK
            //std::cout<<"Received first response from lidar: " <<ToHexString(response) << std::endl;
            bool ack_ok = com->CheckAckResponse(frame, response);

            if (ack_ok) {
              ctx->ack_received = true;
              ctx->is_first_response = false;

              if (ctx->mode == AckMode::DATA_STREAM) {
                // 不回复ACK，继续等待数据

                StartReceiveResponse(ctx, weak_self, frame);
              } else {
                // 普通模式，收到ACK后直接完成
                ctx->timer.cancel();
                ctx->callback(true, {});
              }
            } else {
              ctx->timer.cancel();
              ctx->callback(false, {});
            }
          } else {
            // 后续响应是雷达的数据帧
            // 存储接收到的数据
            packageId_ ++;
            ctx->received_data.insert(ctx->received_data.end(),
                                      ctx->buffer.begin() + DATA_OFFSET,
                                      ctx->buffer.begin() + DATA_LENGTH);

            // 回复数据帧的ACK
            SendAckResponse(ctx->sender_endpoint);

            // 继续接收下一包数据
            if (packageId_ < TOTAL_PACKAGES)
              StartReceiveResponse(ctx, weak_self, frame);
            else {
              ctx->timer.cancel();
              ctx->callback(true, ctx->received_data);
            }
          }
        } else {
          ctx->timer.cancel();
          ctx->callback(false, {});
        }
      });
}

void Communicator::SetLidarMode(LidarMode mode,
                                std::function<void(bool)> callback) {

  auto ctx = std::make_shared<RequestContext>();

  std::lock_guard<std::mutex> lock(mutex_);

  // 默认参数值
  uint8_t mainCmd = 0xA0;
  uint8_t subCmd = 0x51;
  uint8_t cmdParam = 0x04;
  uint8_t cmdContent = 0x00;
  // 根据模式设置参数
  switch (mode) {
  case LidarMode::WORK_MODE:
    cmdContent = 0x00;
    break;
  case LidarMode::LOWENERGY_MODE:
    cmdContent = 0x03;
    break;
  case LidarMode::STANDBY_MODE:
    cmdContent = 0x04;
    break;
  case LidarMode::OTA_MODE:
    cmdContent = 0x05;
    break;
  case LidarMode::RESET:
    cmdParam = 0x01;
    break;
  default:
    cmdContent = 0x00;
    break;
  }

  // 构造请求帧
  std::vector<uint8_t> requestFrame =
      ConstructRequestFrame(mainCmd, subCmd, cmdParam, cmdContent);

  // 发送数据到雷达
  SendAndWaitForAckAsync(requestFrame, callback, "SetLidarMode", 2000);
}

int Communicator::StartUpdateLidar(const std::string &path) {
  if (upgrading_.exchange(true)) {
    std::cerr << "Another upgrade is in progress!" << std::endl;
    return -1;
  }
  // 重置进度状态
  progress_ = {0, 0, true};
  upgrade_status_ = UpgradeStatus::IN_PROGRESS;

  // 1. 验证BIN文件
  BinFileData bin_data;
  if (!ValidateBinFile(path, bin_data)) {
    upgrading_ = false;
    upgrade_status_ = UpgradeStatus::IDLE;
    std::ifstream testFile(path, std::ios::binary);
    if (!testFile) {
      std::cerr << "BIN file not found: " << path << std::endl;
      return FirmwareUpdateStatus::ERROR_FILE_NO_FOUND;
    }
    std::cerr << "BIN file validation failed!" << std::endl;
    return FirmwareUpdateStatus::ERROR_VALIDATION_FAILED;
  }

  // 计算总包数 (PS + PL)
  progress_.total_packets = CalculateTotalPackets(bin_data.ps_data) +
                            CalculateTotalPackets(bin_data.pl_data);
  // 2. 设置OTA模式
  SetLidarMode(LidarMode::OTA_MODE, [this, bin_data](bool success) {
    if (!success) {
      upgrading_ = false;
      upgrade_status_ = UpgradeStatus::IDLE;
      if (update_callback_)
        update_callback_(FirmwareUpdateStatus::ERROR_OTA_MODE_FAILED);
      return;
    } else {
      std::cout << "Lidar mode set to " << LidarMode::OTA_MODE
                << " successfully!" << std::endl;
    }
    std::cout << "[INFO] Waiting for 25 seconds while LiDAR resets..."
              << std::endl;
    std::this_thread::sleep_for(std::chrono::seconds(25));
    // 3. 开始传输PS(主板)数据
    progress_.sent_packets = 0; // 重置已发送包数
    SendFirmwareWithProgress(
        bin_data.ps_data, 0xD7, 0x00, true, [this, bin_data](bool success) {
          if (!success) {
            upgrading_ = false;
            upgrade_status_ = UpgradeStatus::IDLE;
            if (update_callback_) {
              update_callback_(FirmwareUpdateStatus::ERROR_SENDING_DATA);
            }
            return;
          }

          // 4. 开始传输PL(数据版)数据
          upgrade_status_ = UpgradeStatus::IN_PROGRESS;
          progress_.sent_packets =
              CalculateTotalPackets(bin_data.ps_data); // 重置已发送包数
          SendFirmwareWithProgress(
              bin_data.pl_data, 0xD3, 0x00, false, [this](bool success) {
                upgrading_ = false;
                upgrade_status_ = UpgradeStatus::COMPLETED;
                progress_.is_ps_phase = false;
                if (update_callback_) {
                  update_callback_(
                      success ? FirmwareUpdateStatus::UPDATE_SUCCESS
                              : FirmwareUpdateStatus::ERROR_SENDING_DATA);
                }

                // 5. 重启雷达
                auto reset_frame =
                    ConstructRequestFrame(0xA0, 0x51, 0x01, 0x00);
                // 定义重启回调
                auto reset_callback = [this](bool reset_success) {
                  if (reset_success) {
                    std::cout << "Lidar restart command acknowledged."
                              << std::endl;
                  } else {
                    std::cerr << "Lidar restart command failed." << std::endl;
                  }
                };
                SendAndWaitForAckAsync(reset_frame, reset_callback,
                                       "RestartLidar", 1000);
              });
        });
  });

  return 0;
}
// 获取升级进度 (0-100)
int Communicator::GetUpdateProgress() const {
  if (progress_.total_packets == 0)
    return 0;
  return static_cast<int>((progress_.sent_packets * 100) /
                          progress_.total_packets);
}
// 获取升级状态
std::string Communicator::GetUpdateStatus() const {
  switch (upgrade_status_) {
  case UpgradeStatus::IDLE:
    return "Idle";
  case UpgradeStatus::IN_PROGRESS:
    return progress_.is_ps_phase ? "Updating MainBoard" : "Updating DataBoard";
  case UpgradeStatus::COMPLETED:
    return "Completed";
  default:
    return "Unknown";
  }
}

// 带进度跟踪的固件发送
void Communicator::SendFirmwareWithProgress(
    const std::vector<uint8_t> &data, uint8_t subCmd, uint8_t cmdParam,
    bool is_ps, std::function<void(bool)> callback) {

  auto ctx = std::make_shared<SendContext>();
  ctx->data = data;
  ctx->subCmd = subCmd;
  ctx->cmdParam = cmdParam;
  ctx->is_ps = is_ps;
  ctx->total_packets = (data.size() + ctx->packet_size - 1) / ctx->packet_size;
  ctx->current_packet = 1; // 从1开始计数

  // progress_.total_packets = ctx->total_packets;
  // progress_.sent_packets = 0;
  progress_.is_ps_phase = is_ps;

  auto handle_error = [this, callback](FirmwareUpdateStatus error) {
    upgrading_ = false;
    upgrade_status_ = UpgradeStatus::IDLE;
    if (update_callback_)
      update_callback_(error);
    callback(false);
  };

  // 步骤1：发送开始帧
  if (!ctx->is_start_frame_sent) {
    ctx->is_start_frame_sent = true; // 标记已发送开始帧

    auto start_frame = ConstructRequestFrame(0xA4, ctx->subCmd, 0x00, 0x00);
    std::cout << "Sending start frame..." << std::endl;

    SendAndWaitForAckAsync(
        start_frame,
        [this, ctx, callback, handle_error](bool success) {
          if (!success) {
            handle_error(FirmwareUpdateStatus::ERROR_START_TRANSMISSION);
            return;
          }
          std::cout << "Start frame ACK received, begin data transmission"
                    << std::endl;
          SendFirstDataPacket(ctx, callback, handle_error);
        },
        "Start transmission", 25000); // 超时等待20s
    return;
  }

  // 如果已经开始发送，直接发送第一个数据包
  SendFirstDataPacket(ctx, callback, handle_error);
}
// 发送第一个数据包
void Communicator::SendFirstDataPacket(
    std::shared_ptr<SendContext> ctx, std::function<void(bool)> callback,
    const std::function<void(FirmwareUpdateStatus)> &handle_error) {
  if (ctx->current_packet > ctx->total_packets) {
    callback(true);
    return;
  }

  PrepareAndSendPacket(ctx, callback, handle_error);
}

// 准备并发送单个数据包
void Communicator::PrepareAndSendPacket(
    std::shared_ptr<SendContext> ctx, std::function<void(bool)> callback,
    const std::function<void(FirmwareUpdateStatus)> &handle_error) {
  // 准备数据包
  size_t offset = (ctx->current_packet - 1) * ctx->packet_size;

  size_t size = std::min(ctx->packet_size, ctx->data.size() - offset);
  auto packet_data = std::vector<uint8_t>(ctx->data.begin() + offset,
                                          ctx->data.begin() + offset + size);

  auto data_frame = ConstructDataFrame(packet_data, ctx->subCmd, ctx->cmdParam,
                                       ctx->current_packet, ctx->total_packets);

  // std::cout << "Sending packet " << ctx->current_packet
  //          << "/" << ctx->total_packets << std::endl;

  // 发送数据包
  SendAndWaitForAckAsync(
      data_frame,
      [this, ctx, callback, handle_error](bool success) {
        if (!success) {
          handle_error(FirmwareUpdateStatus::ERROR_SENDING_DATA);
          return;
        }

        // 更新进度
        ctx->current_packet++;
        progress_.sent_packets++;
        if (update_callback_) {
          update_callback_(FirmwareUpdateStatus::UPDATE_IN_PROGRESS);
        }

        // 直接检查是否继续发送
        if (ctx->current_packet <= ctx->total_packets) {
          PrepareAndSendPacket(ctx, callback, handle_error);
        } else {
          // 所有包发送完成
          upgrading_ = false;
          // std::cout<<"end of upgrading!"<<std::endl;
          upgrade_status_ = UpgradeStatus::COMPLETED;
          if (!ctx->is_ps) // 当底板PL完成更新，才算真正更新完成
            std::cout << "[STATUS] Update completed! Current status: "
                      << GetUpdateStatus() << std::endl;
          callback(true);
        }
      },
      "Data packet", 2000);
}
void Communicator::QueryLidarInfo(
    std::function<void(bool, const std::vector<uint8_t> &)> callback) {
  uint8_t mainCmd = 0xA4;
  uint8_t subCmd = 0x02;

  std::vector<uint8_t> requestFrame = ConstructRequestFrame(mainCmd, subCmd);

  // 使用DATA_STREAM模式
  SendAndWaitForAckAsync(requestFrame, callback, "QueryLidarInfo", 2000,
                         AckMode::DATA_STREAM);
}
void Communicator::SendAckResponse(
    const boost::asio::ip::udp::endpoint &endpoint) {
  // 构造ACK响应包，根据实际协议实现
  uint8_t subCmd = 0x02;
  std::vector<uint8_t> ack_frame = ConstructAckFrame(subCmd);

  socket_.async_send_to(
      boost::asio::buffer(ack_frame), endpoint,
      [](boost::system::error_code ec, std::size_t /*bytes_sent*/) {
        if (ec) {
          std::cerr << "Failed to send ACK: " << ec.message() << std::endl;
        }
      });
}

std::vector<uint8_t> Communicator::ConstructAckFrame(uint8_t subCmd) {
  // 构造应答帧
  std::vector<uint8_t> ackFrame;

  //////////////////////////////////////////////
  // 应答帧构建（总长度=2帧头 + 32内容 + 2帧尾=36字节）
  //////////////////////////////////////////////

  // [0-1] 帧头 (固定0xFFAA)
  ackFrame.push_back(static_cast<char>(0xFF));
  ackFrame.push_back(static_cast<char>(0xAA));

  // [2-3] 帧长 (固定0x0020 = 32字节)
  ackFrame.push_back(static_cast<char>(0x00));
  ackFrame.push_back(static_cast<char>(0x20));

  // [4-7] 秒级时间戳 (4字节全0)
  ackFrame.insert(ackFrame.end(), 4, 0x00);

  // [8-11] 微秒级时间戳 (4字节全0)
  ackFrame.insert(ackFrame.end(), 4, 0x00);

  // [12] 校验类型 (0x03表示CRC16)
  ackFrame.push_back(static_cast<char>(0x03));

  // [13] 数据帧类型 (0x02应答)
  ackFrame.push_back(static_cast<char>(0x02));

  // [14] 协议版本 (根据实际情况填写)
  ackFrame.push_back(static_cast<char>(0x00));

  // [15-23] 预留 (9字节全0)
  ackFrame.insert(ackFrame.end(), 9, 0x00);

  // [24] 主命令号 (0xA0设备管理帧)
  ackFrame.push_back(static_cast<char>(0xA5));

  // [25] 子命令号 (0x51雷达复位命令)
  ackFrame.push_back(static_cast<char>(subCmd));

  // [26-27] 命令参数 (0x0000)
  ackFrame.push_back(static_cast<char>(0x00));
  ackFrame.push_back(static_cast<char>(0x00));
  // [28] 复位就绪状态 (0x01就绪)
  ackFrame.push_back(static_cast<char>(0x00));

  // [29-31] 预留 (3字节全0)
  ackFrame.insert(ackFrame.end(), 3, 0x00);

  //////////////////////////////////////////////
  // 校验计算（CRC范围：字节2到31，共30字节）
  //////////////////////////////////////////////

  // [32-33] 计算CRC16（从帧长开始到最后一个预留字段）
  uint16_t crc =
      crc16(std::vector<uint8_t>(ackFrame.begin() + 2, ackFrame.end()));
  ackFrame.push_back((crc >> 8) & 0xFF);
  ackFrame.push_back(crc & 0xFF);

  // [34-35] 帧尾 (固定0xEEEE)
  ackFrame.push_back(static_cast<char>(0xEE)); // 起始字节34
  ackFrame.push_back(static_cast<char>(0xEE)); // 起始字节35

  return ackFrame;
}

// 构造单一帧（设置工作模式 & 雷达重启）
std::vector<uint8_t> Communicator::ConstructRequestFrame(uint8_t mainCmd,
                                                         uint8_t subCmd,
                                                         uint8_t cmdParam,
                                                         uint8_t cmdContent) {
  std::vector<uint8_t> requestFrame;

  // [0-1] 帧头 (固定0xFFAA)
  requestFrame.push_back(0xFF);
  requestFrame.push_back(0xAA);

  // [2-3] 帧长 (固定0x0020 = 32)
  requestFrame.push_back(0x00); // 高位字节
  requestFrame.push_back(0x20); // 低位字节

  // [4-7] 秒级时间戳 (4字节全0)
  requestFrame.insert(requestFrame.end(), 4, 0x00);

  // [8-11] 微秒级时间戳 (4字节全0)
  requestFrame.insert(requestFrame.end(), 4, 0x00);

  // [12] 校验类型 (0x03表示CRC16)
  requestFrame.push_back(0x03);

  // [13] 数据帧类型 (0x01请求)
  requestFrame.push_back(0x01);

  // [14] 协议版本 (默认0)
  requestFrame.push_back(0x00);

  // [15-23] 预留 (9字节全0)
  requestFrame.insert(requestFrame.end(), 9, 0x00);

  // [24] 主命令号
  requestFrame.push_back(mainCmd);

  // [25] 子命令号
  requestFrame.push_back(subCmd);

  // [26-27] 命令参数
  requestFrame.push_back(0x00);
  requestFrame.push_back(cmdParam);

  // [28] 参数内容
  if (cmdParam == 0x04) {
    requestFrame.push_back(cmdContent);
  } else {
    requestFrame.push_back(0x00); // 如果不是设置工作模式，则内容为0
  }

  // [29-31] 预留 (3字节全0)
  requestFrame.insert(requestFrame.end(), 3, 0x00);

  // [32-33] 计算CRC16（从帧长开始到最后一个预留字段）
  uint16_t crc =
      crc16(std::vector<uint8_t>(requestFrame.begin() + 2, requestFrame.end()));
  requestFrame.push_back((crc >> 8) & 0xFF);
  requestFrame.push_back(crc & 0xFF);

  // [34-35] 帧尾 (固定0xEEEE)
  requestFrame.push_back(0xEE);
  requestFrame.push_back(0xEE);

  return requestFrame;
}

std::vector<uint8_t>
Communicator::ConstructDataFrame(const std::vector<uint8_t> &data,
                                 uint8_t subCmd, uint8_t cmdParam,
                                 size_t current_pkg, size_t total_packages) {
  if (data.empty()) {
    throw std::invalid_argument("Data is empty in ConstructDataFrame");
  }

  // 构造数据包
  std::vector<uint8_t> frame;
  // 帧头
  frame.insert(frame.end(), {0xFF, 0xAA});
  // 帧长 (固定160字节)
  frame.insert(frame.end(), {0x00, 0xA0});
  // 时间戳
  frame.insert(frame.end(), 8, 0x00);
  // 校验类型
  frame.push_back(0x03);
  // 数据帧类型
  frame.push_back(0x01);
  // 保留字段
  frame.insert(frame.end(), 10, 0x00);
  // 主命令号
  frame.push_back(0xA5);
  // 子命令号
  frame.push_back(subCmd);
  // 命令参数
  frame.insert(frame.end(), {0x00, cmdParam});
  // [28-29]总包数
  frame.push_back((total_packages >> 8) & 0xFF);
  frame.push_back(total_packages & 0xFF);
  // [30-31]包序号
  frame.push_back((current_pkg >> 8) & 0xFF);
  frame.push_back(current_pkg & 0xFF);
  // 数据区
  frame.insert(frame.end(), data.begin(), data.end());
  // 数据填充
  if (data.size() < PACKAGE_DATA_SIZE) {
    frame.insert(frame.end(), PACKAGE_DATA_SIZE - data.size(), 0x00);
  }
  // CRC16
  uint16_t crc = crc16(std::vector<uint8_t>(frame.begin() + 2, frame.end()));
  frame.push_back((crc >> 8) & 0xFF);
  frame.push_back(crc & 0xFF);
  // 帧尾
  frame.insert(frame.end(), {0xEE, 0xEE});
  return frame;
}

uint16_t Communicator::crc16(const std::vector<uint8_t> &data) {
  uint16_t crc = 0xFFFF;
  for (char byte : data) {
    crc ^= static_cast<uint8_t>(byte);
    for (int i = 0; i < 8; ++i) {
      if (crc & 0x0001) {
        crc = (crc >> 1) ^ 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}
std::vector<uint8_t>
Communicator::ConstructParamFrame(const std::vector<uint8_t> &data,
                                  uint8_t mainCmd, uint8_t subCmd,
                                  uint8_t cmdParam) {
  if (data.empty()) {
    throw std::invalid_argument("Data is empty in ConstructDataFrame");
  }
  // 构造数据包
  std::vector<uint8_t> paramFrame;
  // 帧头
  paramFrame.insert(paramFrame.end(), {0xFF, 0xAA});
  // 帧长 (固定252字节)
  paramFrame.insert(paramFrame.end(), {0x00, 0xFC});
  // 时间戳
  paramFrame.insert(paramFrame.end(), 8, 0x00);
  // 校验类型
  paramFrame.push_back(0x03);
  // 数据帧类型
  paramFrame.push_back(0x01);
  // 保留字段
  paramFrame.insert(paramFrame.end(), 10, 0x00);
  // 主命令号
  paramFrame.push_back(mainCmd);
  // 子命令号
  paramFrame.push_back(subCmd);
  // 命令参数
  paramFrame.insert(paramFrame.end(), {0x00, cmdParam});
  // [28-29]数据区

  paramFrame.insert(paramFrame.end(), data.begin(), data.end());

  // 数据填充
  if (data.size() < PARAM_DATA_SIZE) {
    paramFrame.insert(paramFrame.end(), PARAM_DATA_SIZE - data.size(), 0x00);
  }
  // 预留
  paramFrame.insert(paramFrame.end(), 32, 0x00);
  // CRC16
  uint16_t crc =
      crc16(std::vector<uint8_t>(paramFrame.begin() + 2, paramFrame.end()));
  paramFrame.push_back((crc >> 8) & 0xFF);
  paramFrame.push_back(crc & 0xFF);
  // 帧尾
  paramFrame.insert(paramFrame.end(), {0xEE, 0xEE});
  return paramFrame;
}
} // namespace tanway
