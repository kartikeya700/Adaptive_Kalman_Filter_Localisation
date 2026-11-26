Reference Paper 
Section I - The paper is trying to set up the noise covariance matrices Q (process noise) and R (measurement noise) using an estimation approach instead of trial and error. Q is adjusted using an innovation based method and R using a residual based method.
Section II - It explains the setup of a dynamic state estimation model for a synchronous machine, how we use modified euler method (converting the DSE to a discrete state space model).

Reference Book
Ch - 4: 
- We use Gaussians to model sensor outputs as sensors have noise, this noise is represented by variance in Gaussian which basically tells how much belief/confidence we have in that value. 
- Gaussian probabilities are used for tracking, we use two equations named as predict and update for calculating the new probability distributions of the output/states of the system.
Predict = Initial + Function used to predict the next state
Update = Likelihood of measurement * Predict
- Now for Gaussians, when we add two gaussians we get a gaussian with mean as sum of means and variance as sum of variances so, Prior is represented by N(u1+u2, v1^2+v2^2)
When we multiply two gaussians, we get another gaussian proportional to some gaussian basically, for prior*likelihood the distribution will be, N(v1^2u2+v2^2u1/v1^2+v2^2, v1^2v2^2/v1^2+v2^2)
- We can think of multiplication like if we have one value vs if we have two values we will be able to predict the result and be more confident about it thus reducing variance (less wide lobe in gaussian)
- We can write the mean for the product of two gaussians as u = W1u1 + W2u2 and W2 = 1-W1 so, u = Ku1 + (1-K)u2, K here is called the Kalman gain it tells us how much we trust the measurement and how much we distrust the prediction
- The Kalman filter equations are :
1. Predict : x̄ = x + dx; P̄ = P + Q where, x, P ares the mean value and variance of prior state and dx, Q are the mean and variance of the movement or 
2. Update : y (residual) = z - x̄ (z is mean of measurement), K = P̄/P̄+R (Kalman Gain), x = x̄ + Ky, P = (1-K)P̄
- Kalman Filter under diff circumstances :
1. Extreme amount of noise in sensor data - filter works if the process error is very small that is if R >> P
2. Incorrect Process Variance - if we give wrong Q to the filter it would assume that its predictions are correct and stop responding to the measurements
3. Bad Initial Estimates - it gets corrected quickly if we are sure about our belief in sensor relatively and choose the filter variances match actual values
4. Large Noise and Bad Initial Estimate - The filter struggles but still corrects it though it takes a long time to do that. But if we ues our initial measurement as the initial position the filter corrects it faster depending on the amount of noise.
- The Kalman Filter breaks for non-linear systems even without noise or a bad initial guess. This is because we assume constant variance that is the signal changes at a constant speed but for non-linear systems that is not true so when we choose a value between prediction and measurement it is always guaranteed to lag the input as we assumed constant variance when calculating that.
- Fixed Gain Filter : as varaince converges to a constant value so does Kalman Gain (K) thus, we can just hard code it
- x : state of the system; P : varaince of the system; u : movement due to process; Q : noise in the process;
z : measurement; R : measurement noise
- Prior = estimated state before measurement is incorporated
Posterior = estimated state after measurement is incorporated

Ch - 6:
- We will now use this filter on a multivariate system that is, state is represented by multiple variables. So this filter will use a multivariate Gaussian which, uses a vector for its mean and a matrix for its covariance.
- The new equations are:
Predict : x̄ = Fx + Bu ; P̄ = FPF' + Q
where, x, P are the mean and covariance of the system, Q is the process covariance, F is the state transition function on multiplying with x it computes the prior and B & u let us model the control inputs to the system
Update: y = z - Hx̄; K = P̄H'/(HP̄H' + R); x = x̄ + Ky; P = (1 - KH)P̄
where, H is the measurement function, z, R are the measurement mean and covariance, y is the residual and K is the Kalman gain
- We will have to design the state (x, P), the process (F, Q), and the measurement function and if needed the control inputs (B, u)
- State vectors can either be observed (directly measured by a sensor) or hidden (inferred from the observed)
- DESIGN STEPS :
1. State Variable - We will represent the state vector using x which is a column vector or can be represented as transpose of a row vector. 
2. State Covariance - The matrix P is the covariance matrix for the state, the diagonal elements are the variances while the non diagonal elements are the covariances (how much two elements are linked).
3. Process Model - It is the mathematical model which describes the behaviour of the system and helps predict the next state. This is done by the state transition function/matrix F.
4. Process Noise - We account for the noise in the system by adding a process noise covariance matrix Q to P. Nothing is added to x cause the noise is white (mean is zero)
5. Control Function - To incorporate the control signals sent by us into the prediction model
- UPDATE STEPS :
1. Measurement Function - We require this because sometimes what we measure is not what we track so computing the residual becomes difficult. This function converts the state into a measurement. We dont convert the measurement into state because all measurements are not invertible for ex, position can not been converted to velocity.
2. Measurement - modelled by the measurement mean z and measurement covariance matrix R
- Kalman Filter Equations : 
Prediction Equations : Mean - x̄ = Fx + Bu (Run the physics to predict the new state)
                       Covariance - P̄ = FPF' + Q (We can't directly add the variances as the state variables are correlated so, we push the uncertainity through the physics and then add the model's error)
Update Equations : System Uncertainity - S = HP̄H' + R (Total Uncertainity in measurement space) 
                   Kalman Gain - K = P̄H'/S (To select a value between the measurement and prediction based upon our belief in the measurement and prediction)
                   Residual - y = z - Hx̄ (Difference betweent he measurement and the prediction in the measurement units)
                   State Update - x = x̄ + Ky (It scales the residual and converts it back to the state space to give us the new state)
                   Covariance Update - P = (I-KH)P̄ (Updates covariance according to K i.e. if K is large meaning that we trust our measurement more then P is made smaller)
- The notation a|b implies a given evidence of b so, k|k-1 means at step k given the estimate from step k-1 so, it is the prior.