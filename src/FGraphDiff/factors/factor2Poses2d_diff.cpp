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
 *  Created on: May 28, 2024
 *      Author: Aleksei Panchenko
 *              aleksei.panchenko@skoltech.ru
 *              Gonzalo Ferrer
 *              g.ferrer@skoltech.ru
 *              Mobile Robotics Lab, Skoltech
 */

#include <iostream>
#include <vector>
#include <mrob/factors/factor2Poses2d_diff.hpp>


using namespace mrob;


Factor2Poses2d_diff::Factor2Poses2d_diff(const Mat31 &observation, std::shared_ptr<Node> &nodeOrigin,
                               std::shared_ptr<Node> &nodeTarget, const Mat3 &obsInf, bool updateNodeTarget,
                               DiffFactor::robustFactorType robust_type):
        DiffFactor(3, 6, robust_type), obs_(observation), W_(obsInf)
{
    const Mat31 obsOriginal = observation;
    if (nodeOrigin->get_id() < nodeTarget->get_id())
    {
        neighbourNodes_.push_back(nodeOrigin);
        neighbourNodes_.push_back(nodeTarget);
    }
    else
    {
        // we reverse the order and invert the observation function
        neighbourNodes_.push_back(nodeTarget);
        neighbourNodes_.push_back(nodeOrigin);

        // inverse of 2D pose: T^-1 = [R^T, -R^T t; 0, 1]
        const double c = std::cos(obsOriginal(2)),
                     s = std::sin(obsOriginal(2));

        obs_ << -c*obsOriginal(0) - s*obsOriginal(1),
                 s*obsOriginal(1) - c*obsOriginal(1),
                 -obsOriginal(2); 

        // reverse observations to account for this
        obs_ = -observation;
    }
    if (updateNodeTarget)
    {
        // target = origin*observation, using the original (non-inverted) ibservation

        const Mat31 stateOrigin = nodeOrigin->get_state();
        const double c = std::cos(obsOriginal(2)),
                     s = std::sin(obsOriginal(2));
        Mat31 prediction;
        prediction <<   stateOrigin(0) + c*obsOriginal(0)-s*obsOriginal(1),
                        stateOrigin(1) + s*obsOriginal(0)+c*obsOriginal(1),
                        stateOrigin(2) + obsOriginal(2);
        
         Mat31 dx = prediction - nodeTarget->get_state();
        nodeTarget->update(dx);
    }
}


void Factor2Poses2d_diff::evaluate_residuals() {
    // Evaluation of h(i,j)
    Mat31   nodeOrigin = get_neighbour_nodes()->at(0).get()->get_state(),
            nodeTarget = get_neighbour_nodes()->at(1).get()->get_state();

    // r = h(i,j) - obs = Ri^T * (xj- xi) - obs .  From "i", i.e, at its reference frame, we observe xj
    Mat31 h = nodeTarget - nodeOrigin;
    Mat2 RiT;
    double c1 = std::cos(nodeOrigin(2)),
           s1 = std::sin(nodeOrigin(2));
    RiT <<  c1, s1,
           -s1, c1;
    h.head(2) = RiT * h.head(2);
    r_ = h - obs_;
    r_(2) = wrap_angle(r_(2));
}

void Factor2Poses2d_diff::evaluate_jacobians()
{
    Mat31   nodeOrigin = get_neighbour_nodes()->at(0).get()->get_state(),
            nodeTarget = get_neighbour_nodes()->at(1).get()->get_state();

    // r =  Ri^T * (xj- xi) - obs
    // J1 = [-R1^T,    J2 = [R1^T 0]
    //      [  ]           [0    1]
    double c1 = std::cos(nodeOrigin(2)),
           s1 = std::sin(nodeOrigin(2)),
           dx = nodeTarget(0) - nodeOrigin(0),
           dy = nodeTarget(1) - nodeOrigin(1);
    J_ <<   -c1, -s1, -s1*dx + c1*dy,     c1, s1, 0,
             s1, -c1, -c1*dx - s1*dy,    -s1, c1, 0,
              0,   0,    -1,              0,  0, 1;
}

void Factor2Poses2d_diff::evaluate_chi2()
{
    chi2_ = 0.5 * r_.dot(W_ * r_);
}

void mrob::Factor2Poses2d_diff::evaluate_dr_dz()
{
    dr_dz_ = - Mat3::Identity();
}


void Factor2Poses2d_diff::print() const
{
    std::cout << "Printing DiffFactor:" << id_ << ", obs= \n" << obs_
              << "\n Residuals=\n " << r_
              << " \nand Information matrix\n" << W_
              << "\n Calculated Jacobian = \n" << J_
              << "\n Chi2 error = " << chi2_
              << " and neighbour Nodes " << neighbourNodes_.size()
              << std::endl;
}


Factor2Poses2dOdom_diff::Factor2Poses2dOdom_diff(const Mat31 &observation, std::shared_ptr<Node> &nodeOrigin, std::shared_ptr<Node> &nodeTarget,
                         const Mat3 &obsInf, bool updateNodeTarget, DiffFactor::robustFactorType robust_type) :
                         Factor2Poses2d_diff(observation, nodeOrigin, nodeTarget, obsInf, false, robust_type)
{
    assert(nodeOrigin->get_id() < nodeTarget->get_id() && "Factor2Poses2dOdom_diff::Factor2Poses2dodom: Node origin id is posterior to the destination node\n");
    if (updateNodeTarget)
    {
        Mat31 dx = get_odometry_prediction(nodeOrigin->get_state(), obs_) - nodeTarget->get_state();
        nodeTarget->update(dx);
    }
}

void Factor2Poses2dOdom_diff::evaluate_residuals()
{
    // Evaluation of residuals as g (x_origin, observation) - x_dest
    auto    stateOrigin = get_neighbour_nodes()->at(0).get()->get_state(), // x[i - 1]
            stateTarget = get_neighbour_nodes()->at(1).get()->get_state(); // x[i]
    auto prediction = get_odometry_prediction(stateOrigin, obs_);

    r_ =  prediction - stateTarget;
    r_(2) = wrap_angle(r_(2));

}
void Factor2Poses2dOdom_diff::evaluate_jacobians()
{
    // Get the position of node we are traversing from
    Mat31 node1 = get_neighbour_nodes()->at(0).get()->get_state();

    // the prediction uses theta+drot1, so the Jacobian must use the same angle
    const double theta = node1(2) + obs_(0);

    auto s = -obs_(1) * std::sin(theta), c = obs_(1) * std::cos(theta);

    // Jacobians for odometry model which are: G and -I
    J_ <<   1, 0, s,    -1, 0, 0,
            0, 1, c,    0, -1, 0,
            0, 0, 1,    0, 0, -1;
}


void Factor2Poses2dOdom_diff::evaluate_dr_dz()
{
    const Mat31 stateOrigin = get_neighbour_nodes()->at(0)->get_state();
    const double theta =  stateOrigin(2) + obs_(0);

    dr_dz_ << -obs_(1)*std::sin(theta),std::cos(theta),0,
                obs_(1)*std::cos(theta),std::sin(theta),0,
                1,0,1;
}


Mat31 Factor2Poses2dOdom_diff::get_odometry_prediction(Mat31 state, Mat31 motion) {
    state(2) += motion(0);
    state(0) += motion(1) * std::cos(state(2));
    state(1) += motion(1) * std::sin(state(2));
    state(2) += motion(2);

    return state;
}
