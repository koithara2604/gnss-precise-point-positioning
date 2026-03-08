# GNSS Precise Point Positioning

This project implements a Precise Point Positioning (PPP) solution in MATLAB using GNSS code and carrier phase observations.

## Project Overview
The project estimates receiver coordinates in both static and kinematic mode using preprocessed GNSS observations from IGS station POTS. The analysis includes positioning accuracy, precision, residual analysis, and transformation of estimated geocentric coordinates into a local topocentric frame.

## Main Tasks
- Compute static and kinematic PPP solutions
- Build the design matrix and stochastic model
- Apply elevation-dependent weighting
- Estimate receiver coordinates using least-squares approaches
- Transform ECEF coordinates to North-East-Up (NEU)
- Analyse RMSE, standard deviation, and residuals

## Repository Structure
- `code/` – MATLAB implementation of the PPP solution
- `data/` – input dataset used for the exercise
- `report/` – final report in PDF format
- `presentation/` – exercise presentation slides

## Course Context
This project was developed as part of the Master's course  
**Advanced Concepts for Positioning and Navigation**  
at **Leibniz University Hannover**.

## Author
Leeya Don Koithara
