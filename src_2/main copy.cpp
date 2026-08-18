// #include <Form_ControlPanel.h>
// #include <QtWidgets/QApplication>
#include <ros/ros.h>
#include "LeftArm.h"
#include "RightArm.h"
#include "Robot.h"

#include <iostream>
#include <string>
#include <algorithm>
#include <cctype>
#include <thread>
#include <chrono>
#include <string>
#include <sstream>
#include <vector>
#include <cctype>
#include "Manipulator.h"
/// 判斷輸入字串是否為三維座標格式
bool is_coordinate_input(const std::string& s) {
    std::vector<std::string> parts;
    std::stringstream ss(s);
    std::string token;
    
    // 先嘗試以逗號分隔
    if (s.find(',') != std::string::npos) {
        while (std::getline(ss, token, ',')) {
            parts.push_back(token);
        }
    } else {
        // 否則以空格分隔
        while (ss >> token) {
            parts.push_back(token);
        }
    }
    
    // 檢查是否有三個部分
    if (parts.size() != 3) {
        return false;
    }
    
    // 確認每一項都能轉成浮點數
    for (const auto& part : parts) {
        try {
            size_t pos;
            std::stod(part, &pos);
            // 確保整個字串都被解析（沒有剩餘字元）
            if (pos != part.length()) {
                return false;
            }
        } catch (...) {
            return false;
        }
    }
    
    return true;
}

// 解析座標字串，返回 (x, y, z)
std::tuple<double, double, double> parse_coordinates(const std::string& s) {
    // 將逗號替換為空格
    std::string cleaned = s;
    for (char& c : cleaned) {
        if (c == ',') c = ' ';
    }
    
    std::stringstream ss(cleaned);
    double x, y, z;
    ss >> x >> y >> z;
    
    return std::make_tuple(x, y, z);
}
// 輔助函數：檢查字串是否全為數字
bool isDigit(const std::string& str) {
    if (str.empty()) return false;
    return std::all_of(str.begin(), str.end(), ::isdigit);
}
// 輔助函數：轉換為小寫
std::string toLower(std::string str) {
    std::transform(str.begin(), str.end(), str.begin(), ::tolower);
    return str;
}
// 輔助函數：去除前後空白
std::string trim(const std::string& str) {
    size_t first = str.find_first_not_of(" \t\n\r");
    if (first == std::string::npos) return "";
    size_t last = str.find_last_not_of(" \t\n\r");
    return str.substr(first, (last - first + 1));
}
// int main(int argc, char *argv[])
// {
   
//     LeftArm* leftArm = LeftArm::GetLeftArm();
//     // std::cout << "Left Arm Initialized." << std::endl;
    
//     std::string mode;
//     int angle = 0;
//     double acc = 0.3;
//     std::string t;
//     std::string m;
//     std::string s;
//     while (true) {
        
//         std::cout << "請選擇模式 start exit initial（輸入 s, e, i,o,c）：";
//         std::getline(std::cin, t);
//         std::transform(t.begin(), t.end(), t.begin(), ::tolower);
//         if (t == "e") {
//             std::cout << "程式結束\n";
//             break;
//         }
//         if (t == "i") {
//             std::cout << "程式開始\n";
//             std::this_thread::sleep_for(std::chrono::seconds(3));
//             leftArm->setInitialPose();
//             continue;
//         }
//         if (t == "c") {
//             std::cout << "程式開始\n";
//             std::this_thread::sleep_for(std::chrono::seconds(3));
//             leftArm->closeGripper();
//             continue;
//         }
//         if (t == "o") {
//             std::cout << "程式開始\n";
//             std::this_thread::sleep_for(std::chrono::seconds(3));
//             leftArm->openGripper();
//             continue;
//         }
//         if (t != "s") {
//             continue;
//         }
//         if (t=="s"){
//             std::cout << "請輸入文字或 x,y,z 座標（輸入 e 離開）：";
//             std::string input;
//             std::getline(std::cin, input);
            
//             // 去除前後空白
//             input.erase(0, input.find_first_not_of(" \t\n\r"));
//             input.erase(input.find_last_not_of(" \t\n\r") + 1);
            
//             // 檢查是否要離開
//             if (input == "e" || input == "E") {
//                 std::cout << "程式結束" << std::endl;
//                 break;
//             }
            
//             // 檢查是否為座標輸入
//             if (is_coordinate_input(input)) {
//                 auto [X, Y, Z] = parse_coordinates(input);
//                 std::cout << "偵測到座標輸入：x=" << X 
//                         << ", y=" << Y 
//                         << ", z=" << Z << std::endl;
                
//                 std::cout << "請輸入pick_mode 輸入s,d,f,r（side, down, forward, reversal）（輸入 e 離開）：";
//                 std::getline(std::cin, m);
//                 std::transform(m.begin(), m.end(), m.begin(), ::tolower);



//                 if (m == "e") {
//                     std::cout << "程式結束" << std::endl;
//                     break;
//                 }
//                 std::string pick_mode;
//                 if (m == "s") {
//                     pick_mode = "side";
//                 } else if (m == "d") {
//                     pick_mode = "down";
//                 } else if (m == "f") {
//                     pick_mode = "forward";
//                 }else if (m == "r") {
//                     pick_mode = "reversal";
//                 } else {
//                     std::cout << "未知的 pick_mode，預設為 side" << std::endl;
//                     continue;
//                 }
//                 std::cout << "請輸入偏移量（輸入 e 離開）：";
//                 std::getline(std::cin, s);
//                 s = trim(s);
//                 if (toLower(s) == "e") {
//                     std::cout << "程式結束" << std::endl;
//                     // pb.disconnect(physicsClientId=physicsClient);
//                     break;
//                 }
//                 // 檢查是否為數字
//                 if (isDigit(s)) {
//                     try {
//                         int angle = std::stoi(s);
//                         if (angle < 0 || angle > 180) {
//                             std::cout << "Error: angle should be between 0 and 180" << std::endl;
//                             continue;
//                         }
//                         std::cout << "選擇的 偏移量 為: " << angle << std::endl;
//                         leftArm->mode_controll( X,  Y,  Z, pick_mode, angle);
                        
//                     } catch (const std::exception& e) {
//                         std::cout << "Error: Invalid number format" << std::endl;
//                         continue;
//                     }
//                 } else {
//                     std::cout << "Error: Please enter a valid number" << std::endl;
//                     continue;
//                 }
//                 // std::cout << "程式開始\n";
//                 // std::this_thread::sleep_for(std::chrono::seconds(3));

//                 // leftArm->setpositionPose(X, Y, Z);
//                 // // 在這裡加入您的座標處理邏輯
//                 // // 例如：控制機械臂移動到 (X, Y, Z)
//             } else {
//                 std::cout << "無法識別為座標格式，請重新輸入" << std::endl;
//             }
//         }
        
        
//     }
//     // 2. 設定初始姿勢
//     // std::cout << "[MAIN] Setting initial pose..." << std::endl;
//     // leftArm->setInitialPose();

//     // // 等待姿勢到位
//     std::this_thread::sleep_for(std::chrono::seconds(2));

//     return 0;
//     // ros::shutdown();
//     // return 0;
// }
// int main(int argc, char *argv[])
// {
   
//     RightArm* rightArm = RightArm::GetRightArm();
//     // std::cout << "Left Arm Initialized." << std::endl;
//     LeftArm* leftArm = LeftArm::GetLeftArm();
//     std::string mode;
//     int angle = 0;
//     double acc = 0.3;
//     std::string t;
//     std::string m;
//     std::string s;
//     while (true) {
        
//         std::cout << "請選擇模式 start exit initial（輸入 s, e, i,o,c）：";
//         std::getline(std::cin, t);
//         std::transform(t.begin(), t.end(), t.begin(), ::tolower);
//         if (t == "e") {
//             std::cout << "程式結束\n";
//             break;
//         }
//         if (t == "i") {
//             std::cout << "程式開始\n";
//             std::this_thread::sleep_for(std::chrono::seconds(3));
            
//             // 建立兩個執行緒，分別執行左右手臂的初始化
//             std::thread rightThread([&]() {
//                 rightArm->setInitialPose();
//             });
            
//             std::thread leftThread([&]() {
//                 leftArm->setInitialPose();
//             });
            
//             // 等待兩個執行緒都完成
//             rightThread.join();
//             leftThread.join();
//             std::cout << "兩手臂初始化完成\n";
//             continue;
//         }
//         if (t == "c") {
//             std::cout << "程式開始\n";
//             std::this_thread::sleep_for(std::chrono::seconds(3));

//             rightArm->closeGripper();
//             continue;
//         }
//         if (t == "o") {
//             std::cout << "程式開始\n";
//             std::this_thread::sleep_for(std::chrono::seconds(3));
//             rightArm->openGripper();
//             continue;
//         }
//         if (t != "s") {
//             continue;
//         }
//         if (t=="s"){
//             std::cout << "請輸入文字或 x,y,z 座標（輸入 e 離開）：";
//             std::string input;
//             std::getline(std::cin, input);
            
//             // 去除前後空白
//             input.erase(0, input.find_first_not_of(" \t\n\r"));
//             input.erase(input.find_last_not_of(" \t\n\r") + 1);
            
//             // 檢查是否要離開
//             if (input == "e" || input == "E") {
//                 std::cout << "程式結束" << std::endl;
//                 break;
//             }
            
//             // 檢查是否為座標輸入
//             if (is_coordinate_input(input)) {
//                 auto [X, Y, Z] = parse_coordinates(input);
//                 std::cout << "偵測到座標輸入：x=" << X 
//                         << ", y=" << Y 
//                         << ", z=" << Z << std::endl;
                
//                 std::cout << "請輸入pick_mode 輸入s,d,f,r（side, down, forward, reversal）（輸入 e 離開）：";
//                 std::getline(std::cin, m);
//                 std::transform(m.begin(), m.end(), m.begin(), ::tolower);



//                 if (m == "e") {
//                     std::cout << "程式結束" << std::endl;
//                     break;
//                 }
//                 std::string pick_mode;
//                 if (m == "s") {
//                     pick_mode = "side";
//                 } else if (m == "d") {
//                     pick_mode = "down";
//                 } else if (m == "f") {
//                     pick_mode = "forward";
//                 }else if (m == "r") {
//                     pick_mode = "reversal";
//                 } else {
//                     std::cout << "未知的 pick_mode，預設為 side" << std::endl;
//                     continue;
//                 }
//                 std::cout << "請輸入偏移量（輸入 e 離開）：";
//                 std::getline(std::cin, s);
//                 s = trim(s);
//                 if (toLower(s) == "e") {
//                     std::cout << "程式結束" << std::endl;
//                     break;
//                 }
//                 // 檢查是否為數字
//                 if (isDigit(s)) {
//                     try {
//                         int angle = std::stoi(s);
//                         if (angle < 0 || angle > 180) {
//                             std::cout << "Error: angle should be between 0 and 180" << std::endl;
//                             continue;
//                         }
//                         std::cout << "選擇的 偏移量 為: " << angle << std::endl;
//                         rightArm->mode_controll( X,  Y,  Z, pick_mode, angle);
                        
//                     } catch (const std::exception& e) {
//                         std::cout << "Error: Invalid number format" << std::endl;
//                         continue;
//                     }
//                 } else {
//                     std::cout << "Error: Please enter a valid number" << std::endl;
//                     continue;
//                 }
//                 // std::cout << "程式開始\n";
//                 // std::this_thread::sleep_for(std::chrono::seconds(3));

//                 // leftArm->setpositionPose(X, Y, Z);
//                 // // 在這裡加入您的座標處理邏輯
//                 // // 例如：控制機械臂移動到 (X, Y, Z)
//             } else {
//                 std::cout << "無法識別為座標格式，請重新輸入" << std::endl;
//             }
//         }
        
        
//     }
//     // 2. 設定初始姿勢
//     // std::cout << "[MAIN] Setting initial pose..." << std::endl;
//     // leftArm->setInitialPose();

//     // // 等待姿勢到位
//     std::this_thread::sleep_for(std::chrono::seconds(2));

//     return 0;
//     // ros::shutdown();
//     // return 0;
// }
int main(int argc, char *argv[])
{
   
    // RightArm* rightArm = RightArm::GetRightArm();
    // // std::cout << "Left Arm Initialized." << std::endl;
    // LeftArm* leftArm = LeftArm::GetLeftArm();
    Robot* robot = Robot::GetRobot();
    std::string mode;
    int angle = 0;
    std::string t;
    std::string ty;
    std::string m;
    std::string s;
    std::string arm;
    while (true) {
        
        std::cout << "請選擇模式 start exit initial（輸入 s, e, i）：";
        std::getline(std::cin, t);
        std::transform(t.begin(), t.end(), t.begin(), ::tolower);
        if (t == "e") {
            std::cout << "程式結束\n";
            break;
        }
        if (t == "i") {
            std::cout << "程式開始\n";
            std::this_thread::sleep_for(std::chrono::seconds(3));
            robot->Initialize();
            std::cout << "兩手臂初始化完成\n";
            continue;
        }
        if (t != "s") {
            continue;
        }
        
       
        if (t=="s"){
            std::cout << "請選擇模式 left right sychron（輸入 l, r, s）：";
            std::getline(std::cin, ty);
            std::transform(ty.begin(), ty.end(), ty.begin(), ::tolower);

            std::cout << "請選擇模式 move open_gripper close_gripper （輸入 m, o, c）：";
            std::getline(std::cin, s);
            std::transform(s.begin(), s.end(), s.begin(), ::tolower);


            if (ty == "s")
            {
                if (s == "m") {
                    std::cout << "請輸入文字或 x,y,z 座標（輸入 e 離開）：";
                    std::string input;
                    std::getline(std::cin, input);
                    
                    // 去除前後空白
                    input.erase(0, input.find_first_not_of(" \t\n\r"));
                    input.erase(input.find_last_not_of(" \t\n\r") + 1);
                    
                    // 檢查是否要離開
                    if (input == "e" || input == "E") {
                        std::cout << "程式結束" << std::endl;
                        break;
                    }
                    
                    if (is_coordinate_input(input)) {
                        auto [X, Y, Z] = parse_coordinates(input);
                        std::cout << "偵測到座標輸入：x=" << X 
                                << ", y=" << Y 
                                << ", z=" << Z << std::endl;
                        
                        std::cout << "請輸入pick_mode 輸入s,d,f,r（side, down, forward, reversal）（輸入 e 離開）：";
                        std::getline(std::cin, m);
                        std::transform(m.begin(), m.end(), m.begin(), ::tolower);



                        if (m == "e") {
                            std::cout << "程式結束" << std::endl;
                            break;
                        }
                        std::string pick_mode;
                        if (m == "s") {
                            pick_mode = "side";
                        } else if (m == "d") {
                            pick_mode = "down";
                        } else if (m == "f") {
                            pick_mode = "forward";
                        }else if (m == "r") {
                            pick_mode = "reversal";
                        } else {
                            std::cout << "未知的 pick_mode，預設為 side" << std::endl;
                            continue;
                        }
                        robot->synchronizeMove( X,  Y,  Z, pick_mode, 250);
                    } else {
                        std::cout << "無法識別為座標格式，請重新輸入" << std::endl;
                    }
                }
                else if (s == "o") {
                    // robot->openGripper("left");
                    continue;
                }
                else if (s == "c") {
                    // robot->closeGripper("left");
                    continue;
                }
                else {
                    std::cout << "未知的 模式，請重新輸入" << std::endl;
                    continue;
                }
            }
            else if (ty == "l" || ty == "r"){
                if (ty =="l")   arm = "left";
                if (ty =="r")   arm = "right";
                if (s == "m") {
                    std::cout << "請輸入文字或 x,y,z 座標（輸入 e 離開）：";
                    std::string input;
                    std::getline(std::cin, input);
                    
                    // 去除前後空白
                    input.erase(0, input.find_first_not_of(" \t\n\r"));
                    input.erase(input.find_last_not_of(" \t\n\r") + 1);
                    
                    // 檢查是否要離開
                    if (input == "e" || input == "E") {
                        std::cout << "程式結束" << std::endl;
                        break;
                    }
                    
                    if (is_coordinate_input(input)) {
                        auto [X, Y, Z] = parse_coordinates(input);
                        std::cout << "偵測到座標輸入：x=" << X 
                                << ", y=" << Y 
                                << ", z=" << Z << std::endl;
                        
                        std::cout << "請輸入pick_mode 輸入s,d,f,r（side, down, forward, reversal）（輸入 e 離開）：";
                        std::getline(std::cin, m);
                        std::transform(m.begin(), m.end(), m.begin(), ::tolower);



                        if (m == "e") {
                            std::cout << "程式結束" << std::endl;
                            break;
                        }
                        std::string pick_mode;
                        if (m == "s") {
                            pick_mode = "side";
                        } else if (m == "d") {
                            pick_mode = "down";
                        } else if (m == "f") {
                            pick_mode = "forward";
                        }else if (m == "r") {
                            pick_mode = "reversal";
                        } else {
                            std::cout << "未知的 pick_mode，預設為 side" << std::endl;
                            continue;
                        }
                        std::cout << "請輸入偏移量（輸入 e 離開）：";
                        std::getline(std::cin, s);
                        s = trim(s);
                        if (toLower(s) == "e") {
                            std::cout << "程式結束" << std::endl;
                            break;
                        }
                        // 檢查是否為數字
                        if (isDigit(s)) {
                            try {
                                int angle = std::stoi(s);
                                if (angle < 0 || angle > 180) {
                                    std::cout << "Error: angle should be between 0 and 180" << std::endl;
                                    continue;
                                }
                                std::cout << "選擇的 偏移量 為: " << angle << std::endl;
                                robot->singleArmMove( arm, X,  Y,  Z, pick_mode, angle);
                                
                            } catch (const std::exception& e) {
                                std::cout << "Error: Invalid number format" << std::endl;
                                continue;
                            }
                        } else {
                            std::cout << "Error: Please enter a valid number" << std::endl;
                            continue;
                        }
                    } else {
                        std::cout << "無法識別為座標格式，請重新輸入" << std::endl;
                    }
                }
                else if (s == "o") {
                    robot->openGripper(arm);
                    continue;
                }
                else if (s == "c") {
                    robot->closeGripper(arm);
                    continue;
                }
                else {
                    std::cout << "未知的 模式，請重新輸入" << std::endl;
                    continue;
                }
            }
            else{
                std::cout << "未知的 模式，請重新輸入" << std::endl;
                continue;
            }
           
        }
        
        
    }
    return 0;
}
