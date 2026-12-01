/* Copyright (c) 2022, Gonzalo Ferrer
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 *
 * example_solver_2d.cpp
 *
 *  Created on: May 28, 2024
 *      Author: Aleksei Panchenko
 *              aleksei.panchenko@skoltech.ru
 *              Mobile Robotics Lab, Skoltech
 */


#include "mrob/factor_graph_diff_solve.hpp"
#include "mrob/factor_graph.hpp"
#include "mrob/factors/factor1Pose3d_diff.hpp"
#include "mrob/factors/factor2Poses3d_diff.hpp"
#include "mrob/factors/nodePose3d.hpp"
#include "mrob/matrix_base.hpp"


#include <iostream>
# include <vector>

int main ()
{

    // T_1 =   mrob.SE3([0, 0, 0, 0, 0, 0])
    // T_2 =   mrob.SE3([0, 0, 0, 1, 0, 0])
    // T_obs = mrob.SE3([0.1, 0.2, 0.3, 1, 0.2, 0.3])

    // inf_obs_odo = np.identity(6)*1e+1
    // inf_obs_gps = np.identity(6)*1e+1


    std::vector<mrob::factor_id_t> diff_factor_idx;
    mrob::FGraphDiffSolve graph;

    
    std::shared_ptr<mrob::Node> n1(new mrob::NodePose3d(mrob::SE3(mrob::Mat61(0,0,0,0,0,0)),mrob::Node::nodeMode::ANCHOR));
    graph.add_node(n1);

    std::shared_ptr<mrob::Node> n2(new mrob::NodePose3d(mrob::SE3(mrob::Mat61(0,0,0,1,0,0))));
    graph.add_node(n2);

    mrob::Mat6 obsInformation= mrob::Mat6::Identity();

    mrob::Mat61 obs;
    obs = mrob::Mat61::Zero();

    obs << 0,0,0,0,0,0;

    std::shared_ptr<mrob::DiffFactor> f1(new mrob::Factor1Pose3d_diff(mrob::SE3(obs),n1,obsInformation*10));
    diff_factor_idx.emplace_back(graph.add_factor(f1));

    obs << 0.1, 0.2, 0.3, 1, 0.2, 0.3;
    std::shared_ptr<mrob::DiffFactor> f2(new mrob::Factor2Poses3d_diff(mrob::SE3(obs),n1,n2,obsInformation*10));
    diff_factor_idx.emplace_back(graph.add_factor(f2));

    obs << 0,0,0,1,0,0;
    std::shared_ptr<mrob::DiffFactor> gnss_2(new mrob::Factor1Pose3d_diff(mrob::SE3(obs),n2, obsInformation*10));
    diff_factor_idx.emplace_back(graph.add_factor(gnss_2));

    // solve the Gauss Newton optimization
    // graph.print(true);
    // for (int i = 0; i<10; i++)
        // graph.solve(mrob::FGraphDiffSolve::GN);

    graph.build_jacobians();



    std::cout << "odo_dr_dz" << std::endl;
    auto odo2 = graph.get_factor_dr_dz(1);
    std::cout << odo2 << std::endl;


    graph.solve(mrob::FGraphDiffSolve::LM);
    graph.build_jacobians();

    std::cout << "==================================================\n" << std::endl;
    auto A = graph.get_adjacency_matrix();
    std::cout << A << std::endl;
    std::cout << "==================================================\n" << std::endl;

        
    std::cout << "==================================================\n" << std::endl;
    auto jac = graph.get_dr_dz();
    std::cout << jac << std::endl;
    std::cout << "==================================================\n" << std::endl;

    std::cout << "==================================================\n" << std::endl;
    auto jac2 = graph.get_dx_dz();
    std::cout << jac2 << std::endl;
    std::cout << "==================================================\n" << std::endl;

    // graph.print(true);

    std::cout << "==================================================\n" << std::endl;

    std::cout << "\nSolved, chi2 = " << graph.chi2() << std::endl;

    std::cout << "==================================================\n" << std::endl;
    auto result = graph.get_estimated_state();
    for (auto x : result)
    {
        std::cout << x << std::endl;
    }
    std::cout << "==================================================\n" << std::endl;


    auto odo1 = graph.get_factor_dr_dz(0);
    std::cout << odo1 << std::endl;


    auto odo3 = graph.get_factor_dr_dz(2);
    std::cout << odo3 << std::endl;


    return 0;
}
