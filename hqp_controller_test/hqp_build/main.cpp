#include <iostream>
#include <string>
#include <vector>
#include <chrono> // 用于高精度计时
#include <Eigen/Dense>

#include "hqp_solver.h" // 包含我们自己的求解器头文件

// 辅助函数，用于打印矩阵/向量的信息
void print_vector_info(const Eigen::VectorXd& vec, const std::string& name) {
    std::cout << "--- " << name << " ---" << std::endl;
    std::cout << "Size: " << vec.size() << std::endl;
    std::cout << "Norm: " << vec.norm() << std::endl << std::endl;
}

int main() {
    // --- 1. 设置模拟参数 ---
    const int n_joints = 7;
    const double dt = 0.001;
    const int task_dim = 6;
    const int num_iterations = 1000;

    std::cout << "--- C++ Standalone HQP Solver Performance Test ---" << std::endl;
    std::cout << "Number of joints: " << n_joints << std::endl;
    std::cout << "Number of iterations: " << num_iterations << std::endl << std::endl;

    // --- 2. 实例化求解器 ---
    // 这个操作在循环外完成，模拟了在机器人控制器初始化时创建求解器的真实场景
    HQPSolver solver(n_joints, dt);

    // --- 3. 准备输入数据 (使用随机值模拟Python的输入) ---
    // 在真实场景中，这些数据在每次循环都会更新，但为了简化测试，我们这里只生成一次
    // 这样做对求解时间的测试影响不大，因为主要耗时在QP求解本身，而不是数据生成。
    srand(123);
    Eigen::VectorXd q_current = Eigen::VectorXd::Random(n_joints);
    Eigen::VectorXd v_current = Eigen::VectorXd::Random(n_joints) * 0.5;
    Eigen::MatrixXd J = Eigen::MatrixXd::Random(task_dim, n_joints);
    Eigen::MatrixXd J_dot = Eigen::MatrixXd::Random(task_dim, n_joints);
    Eigen::MatrixXd A = Eigen::MatrixXd::Random(n_joints, n_joints);
    Eigen::MatrixXd M = A.transpose() * A + Eigen::MatrixXd::Identity(n_joints, n_joints) * 1e-3;
    Eigen::MatrixXd N = Eigen::MatrixXd::Random(n_joints, n_joints);
    Eigen::MatrixXd Lambda_inv = Eigen::MatrixXd::Random(task_dim, task_dim);
    Eigen::VectorXd f_r = Eigen::VectorXd::Random(task_dim);
    Eigen::VectorXd acc_des_task = Eigen::VectorXd::Random(task_dim);
    Eigen::VectorXd q_ddot_null_desired = Eigen::VectorXd::Random(n_joints);
    Eigen::VectorXd q_min = Eigen::VectorXd::Constant(n_joints, -2.5);
    Eigen::VectorXd q_max = Eigen::VectorXd::Constant(n_joints, 2.5);
    Eigen::VectorXd v_min = Eigen::VectorXd::Constant(n_joints, -1.2);
    Eigen::VectorXd v_max = Eigen::VectorXd::Constant(n_joints, 1.2);
    Eigen::VectorXd tau_min = Eigen::VectorXd::Constant(n_joints, -87.0 * 0.7);
    Eigen::VectorXd tau_max = Eigen::VectorXd::Constant(n_joints, 87.0 * 0.15);

    std::cout << "--- Input Data Initialized ---\n" << std::endl;
    
    // 创建一个变量来存储最后一次的结果，以便验证
    HQPResult last_result;

    // --- 4. 开始计时和性能测试 ---
    std::cout << "--- Starting performance test... ---" << std::endl;
    
    // 使用 chrono 获取高精度时间点
    auto start_time = std::chrono::high_resolution_clock::now();

    for (int i = 0; i < num_iterations; ++i) {
        // 在实际应用中，可以在这里更新输入数据
        // q_current = ...; v_current = ...; etc.
        
        last_result = solver.solve(
            q_current, v_current,
            J, J_dot, M, N, Lambda_inv,
            f_r, acc_des_task,
            q_ddot_null_desired,
            q_min, q_max, v_min, v_max, tau_min, tau_max
        );
    }

    auto end_time = std::chrono::high_resolution_clock::now();
    std::cout << "--- Performance test finished. ---\n" << std::endl;

    // --- 5. 计算并打印性能报告 ---
    // 计算总耗时
    std::chrono::duration<double, std::milli> total_duration_ms = end_time - start_time;
    // 计算平均耗时
    double average_duration_ms = total_duration_ms.count() / num_iterations;
    double average_duration_us = average_duration_ms * 1000.0; // 转换为微秒

    std::cout << "=============== PERFORMANCE REPORT ===============" << std::endl;
    std::cout << "Total iterations:      " << num_iterations << std::endl;
    std::cout << "Total time elapsed:    " << total_duration_ms.count() << " ms" << std::endl;
    std::cout << "Average time per solve: " << average_duration_ms << " ms" << std::endl;
    std::cout << "Average time per solve: " << average_duration_us << " us (microseconds)" << std::endl;
    std::cout << "==================================================" << std::endl << std::endl;


    // --- 6. 打印最后一次运行的结果以供验证 ---
    std::cout << "=============== LAST RUN RESULTS ===============" << std::endl;
    print_vector_info(last_result.q_ddot_task_optimal, "QP1 Optimal Solution (q_ddot_task_optimal)");
    print_vector_info(last_result.q_ddot_null_optimal, "QP2 Optimal Solution (q_ddot_null_optimal)");
    std::cout << "==============================================" << std::endl;

    return 0;
}