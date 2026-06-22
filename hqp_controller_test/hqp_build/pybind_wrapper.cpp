#include <pybind11/pybind11.h>
#include <pybind11/numpy.h>
#include <pybind11/eigen.h>
#include <pybind11/stl.h>
#include "hqp_solver.h" // 确保这个头文件在同一目录下

namespace py = pybind11;

namespace {
using Array1d = py::array_t<double, py::array::c_style | py::array::forcecast>;
using Array2d = py::array_t<double, py::array::c_style | py::array::forcecast>;

Eigen::VectorXd as_vector(const Array1d& arr, const char* name, py::ssize_t expected = -1) {
    if (arr.ndim() != 1) {
        throw py::value_error(std::string(name) + " must be a 1-D array");
    }
    if (expected > 0 && arr.shape(0) != expected) {
        throw py::value_error(std::string(name) + " size mismatch");
    }
    return Eigen::Map<const Eigen::VectorXd>(arr.data(), arr.shape(0));
}

Eigen::MatrixXd as_matrix(const Array2d& arr, const char* name, py::ssize_t expected_rows = -1, py::ssize_t expected_cols = -1) {
    if (arr.ndim() != 2) {
        throw py::value_error(std::string(name) + " must be a 2-D array");
    }
    if (expected_rows > 0 && arr.shape(0) != expected_rows) {
        throw py::value_error(std::string(name) + " row mismatch");
    }
    if (expected_cols > 0 && arr.shape(1) != expected_cols) {
        throw py::value_error(std::string(name) + " column mismatch");
    }
    Eigen::Map<const Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>> map(arr.data(), arr.shape(0), arr.shape(1));
    return Eigen::MatrixXd(map); // copy to column-major
}
} // namespace

// PYBIND11_MODULE宏创建了一个Python模块入口点
// 第一个参数 "hqp_fast_solver" 是Python中 `import` 时使用的模块名
PYBIND11_MODULE(hqp_fast_solver, m) {
    m.doc() = "High-performance HQP solver for impedance control using Proxsuite and C++";

    // 1. 绑定 HQPResult 结构体
    // 这允许Python代码访问返回对象的属性
    py::class_<HQPResult>(m, "HQPResult")
        .def(py::init<>()) // 默认构造函数
        .def_readwrite("q_ddot_task_optimal", &HQPResult::q_ddot_task_optimal)
        .def_readwrite("q_ddot_null_optimal", &HQPResult::q_ddot_null_optimal)
        .def_readwrite("overall_flag", &HQPResult::overall_flag)
        .def_readwrite("overall_status", &HQPResult::overall_status)
        .def_readwrite("level0_qp_status_flag", &HQPResult::level0_qp_status_flag)
        .def_readwrite("level1_qp_status_flag", &HQPResult::level1_qp_status_flag)
        .def_readwrite("level0_status", &HQPResult::level0_status)
        .def_readwrite("level1_status", &HQPResult::level1_status)
        .def_readwrite("level0_action_flag", &HQPResult::level0_action_flag)
        .def_readwrite("level1_action_flag", &HQPResult::level1_action_flag)
        .def_readwrite("level0_action_status", &HQPResult::level0_action_status)
        .def_readwrite("level1_action_status", &HQPResult::level1_action_status)
        .def_readwrite("level0_iter", &HQPResult::level0_iter)
        .def_readwrite("level1_iter", &HQPResult::level1_iter)
        .def_readwrite("level0_solve_time_us", &HQPResult::level0_solve_time_us)
        .def_readwrite("level1_solve_time_us", &HQPResult::level1_solve_time_us)
        .def_readwrite("total_qp_solve_time_us", &HQPResult::total_qp_solve_time_us)
        .def_readwrite("level1_timeout_limit_us", &HQPResult::level1_timeout_limit_us)
        .def_readwrite("level0_solution_finite", &HQPResult::level0_solution_finite)
        .def_readwrite("level1_solution_finite", &HQPResult::level1_solution_finite)
        .def_readwrite("level0_bound_violation", &HQPResult::level0_bound_violation)
        .def_readwrite("level1_zero_feasibility_violation", &HQPResult::level1_zero_feasibility_violation);

    // 2. 绑定 HQPSolver 类
    py::class_<HQPSolver>(m, "HQPSolver")
        // 绑定构造函数
        .def(py::init<int, double>(), py::arg("n_joints"), py::arg("dt"),
             "Constructor for the HQP solver. Pre-allocates memory.")
        .def("dof", &HQPSolver::dof)
        
        // 绑定核心的 solve 方法
        .def("solve",
             [](HQPSolver& self,
                Array1d q_current,
                Array1d v_current,
                Array2d J,
                Array2d J_dot,
                Array2d M,
                Array2d N,
                Array2d Lambda_inv,
                Array1d f_r,
                Array1d acc_des_task,
                Array1d q_ddot_null_desired,
                Array1d q_min, Array1d q_max,
                Array1d v_min, Array1d v_max,
                Array1d tau_min, Array1d tau_max) {
                 const auto n = self.dof();
                 const auto task_dim = J.shape(0);

                 auto q_cur = as_vector(q_current, "q_current", n);
                 auto v_cur = as_vector(v_current, "v_current", n);
                 auto J_e = as_matrix(J, "J", task_dim, n);
                 auto Jdot_e = as_matrix(J_dot, "J_dot", task_dim, n);
                 auto M_e = as_matrix(M, "M", n, n);
                 auto N_e = as_matrix(N, "N", n, n);
                 auto Lambda_inv_e = as_matrix(Lambda_inv, "Lambda_inv", task_dim, task_dim);
                 auto f_r_e = as_vector(f_r, "f_r", task_dim);
                 auto acc_des_task_e = as_vector(acc_des_task, "acc_des_task", task_dim);
                 auto q_ddot_null_desired_e = as_vector(q_ddot_null_desired, "q_ddot_null_desired", n);
                 auto q_min_e = as_vector(q_min, "q_min", n);
                 auto q_max_e = as_vector(q_max, "q_max", n);
                 auto v_min_e = as_vector(v_min, "v_min", n);
                 auto v_max_e = as_vector(v_max, "v_max", n);
                 auto tau_min_e = as_vector(tau_min, "tau_min", n);
                 auto tau_max_e = as_vector(tau_max, "tau_max", n);

                 return self.solve(q_cur, v_cur, J_e, Jdot_e, M_e, N_e, Lambda_inv_e,
                                   f_r_e, acc_des_task_e, q_ddot_null_desired_e,
                                   q_min_e, q_max_e, v_min_e, v_max_e, tau_min_e, tau_max_e);
             },
             // 为Python侧的参数命名，提高可读性
             py::arg("q_current"),
             py::arg("v_current"),
             py::arg("J"),
             py::arg("J_dot"),
             py::arg("M"),
             py::arg("N"),
             py::arg("Lambda_inv"),
             py::arg("f_r"),
             py::arg("acc_des_task"),
             py::arg("q_ddot_null_desired"),
             py::arg("q_min"), py::arg("q_max"),
             py::arg("v_min"), py::arg("v_max"),
             py::arg("tau_min"), py::arg("tau_max"),
             "Solves the two-stage QP problem and returns optimal accelerations."
        );
}
