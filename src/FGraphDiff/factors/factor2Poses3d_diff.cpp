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
 * factor2Poses3d_diff.cpp
 *
 *  Created on: Feb 26, 2024
 *      Author: Aleksei Panchenko
 *              aleksei.panchenko@skoltech.ru
 *              Gonzalo Ferrer
 *              g.ferrer@skoltech.ru
 *              Mobile Robotics Lab, Skoltech
 */


#include "mrob/factors/factor2Poses3d_diff.hpp"

#include <iostream>

using namespace mrob;


Factor2Poses3d_diff::Factor2Poses3d_diff(const Mat4 &observation, std::shared_ptr<Node> &nodeOrigin,
        std::shared_ptr<Node> &nodeTarget, const Mat6 &obsInf, bool updateNodeTarget,
        DiffFactor::robustFactorType robust_type):
        DiffFactor(6,12,robust_type), Tobs_(observation), W_(obsInf)
{
    const SE3 obsOriginal = Tobs_;
    if (nodeOrigin->get_id() < nodeTarget->get_id())
    {
        neighbourNodes_.push_back(nodeOrigin);
        neighbourNodes_.push_back(nodeTarget);
    }
    else
    {
        //neighbourNodes_.push_back(nodeTarget);
        //neighbourNodes_.push_back(nodeOrigin);

        // inverse observations to correctly modify this
        //Tobs_.inv();
        
        //to Alexey: I have removed this reverse option becasue  If reversed, this affect the gradient of d/dz and it requires
        // a minus sign and the adjoint is different... 
        assert(0 && "Factor2Poses3d_diff::Factor2Poses3d_diff: Order must be preserved for this factor.");
    }
    if (updateNodeTarget)
    {
        // Updates the child node such that it matches the odometry observation
        // carefull on the reference frame that Tobs is expressed at the X_origin frame, hence this change:
        Mat4 TxOrigin = nodeOrigin->get_state();
        nodeTarget->set_state( TxOrigin * obsOriginal.T() );
    }
}

Factor2Poses3d_diff::Factor2Poses3d_diff(const SE3 &observation, std::shared_ptr<Node> &nodeOrigin,
        std::shared_ptr<Node> &nodeTarget, const Mat6 &obsInf, bool updateNodeTarget,
        DiffFactor::robustFactorType robust_type):
        DiffFactor(6,12, robust_type), Tobs_(observation), W_(obsInf)
{
    const SE3 obsOriginal = Tobs_;
    if (nodeOrigin->get_id() < nodeTarget->get_id())
    {
        neighbourNodes_.push_back(nodeOrigin);
        neighbourNodes_.push_back(nodeTarget);
    }
    else
    {   
        assert(0 && "Factor2Poses3d_diff::Factor2Poses3d_diff: Order must be preserved for this factor.");
    }
    if (updateNodeTarget)
    {
        // Updates the child node such that it matches the odometry observation
        // carefull on the reference frame that Tobs is expressed at the X_origin frame, hence this change:
        Mat4 TxOrigin = nodeOrigin->get_state();
        nodeTarget->set_state( TxOrigin * obsOriginal.T() );
    }
}


void Factor2Poses3d_diff::evaluate_residuals()
{
    // From Origin we observe Target such that: T_o * T_obs = T_t
    // Tr = Txo * Tobs * Txt^-1
    // NOTE: We could also use the adjoint to refer the manifold coordinates obs w.r.t xo but in this case that
    // does not briung any advantage on the xo to the global frame (identity)
    // (xo reference)T_obs * T_xo  = T_xo * (global)T_obs. (rhs is what we use here)
    Mat4 TxOrigin = get_neighbour_nodes()->at(0)->get_state();
    Mat4 TxTarget = get_neighbour_nodes()->at(1)->get_state();
    Tr_ = SE3(TxOrigin) * Tobs_ * SE3(TxTarget).inv();
    r_ = Tr_.ln_vee();

}
void Factor2Poses3d_diff::evaluate_jacobians()
{
    // it assumes you already have evaluated residuals
    Mat6 inv_left_jacobian;
    inv_left_jacobian = inv_left_jacobian_SE3(r_);
    J_.topLeftCorner<6,6>() = inv_left_jacobian;
    J_.topRightCorner<6,6>() = -inv_left_jacobian*Tr_.adj();
}

void Factor2Poses3d_diff::evaluate_chi2()
{
    chi2_ = 0.5 * r_.dot(W_ * r_);
}
void Factor2Poses3d_diff::print() const
{
    std::cout << "Printing Factor: " << id_ << ", obs= \n" << Tobs_.T()
              << "\n Residuals= \n" << r_
              << " \nand Information matrix\n" << W_
              << "\n Calculated Jacobian = \n" << J_
              << "\n Chi2 error = " << chi2_
              << " and neighbour Node ids: " << neighbourNodes_[0]->get_id()
              << ", " << neighbourNodes_[1]->get_id()
              << std::endl;
}

void Factor2Poses3d_diff::evaluate_dr_dz()
{
    Mat4 TxOrigin = get_neighbour_nodes()->at(0)->get_state();
    SE3 Tx = SE3(TxOrigin);
    dr_dz_ =  inv_left_jacobian_SE3(r_) * Tx.adj();
}