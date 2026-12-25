# PathPlanning_GridFreePathPlanners_Greedy

<!--
The following template is based on:
Best-README-Template
Search for this, and you will find!
>
<!-- PROJECT LOGO -->
<br />
<p align="center">
  <!-- <a href="https://github.com/ivsg-psu/FeatureExtraction_Association_PointToPointAssociation">
    <img src="images/logo.png" alt="Logo" width="80" height="80">
  </a> -->

  <h2 align="center"> PathPlanning_GridFreePathPlanners_Greedy
  </h2>

  <pre align="center">
    <img src=".\Images\PathPlanning_GridFreePathPlanners_Greedy.jpg" alt="main PathPlanning_GridFreePathPlanners_Greedy picture" width="960" height="540">
    <font size="-2">Photo by <a href="https://unsplash.com/@hcmorr?utm_source=unsplash&utm_medium=referral&utm_content=creditCopyText">Hanna Morris</a> on <a href="https://unsplash.com/photos/sign-illustration-_XXNjSziZuA?utm_source=unsplash&utm_medium=referral&utm_content=creditCopyText">Unsplash</a></font>
</pre>

  <p align="center">
    The purpose of this repo is to demonstrate a "Greedy" path planner.
    <br />
    <!-- a href="https://github.com/ivsg-psu/FeatureExtraction_Association_PointToPointAssociation"><strong>Explore the docs »</strong></a>
    <br />
    <br />
    <a href="https://github.com/ivsg-psu/FeatureExtraction_Association_PointToPointAssociation/tree/main/Documents">View Demo</a>
    <a href="https://github.com/ivsg-psu/FeatureExtraction_Association_PointToPointAssociation/issues">Report Bug</a>
    <a href="https://github.com/ivsg-psu/FeatureExtraction_Association_PointToPointAssociation/issues">Request Feature</a -->
  </p>
</p>

***

<!-- TABLE OF CONTENTS -->
<details open="open">
  <summary><h2 style="display: inline-block">Table of Contents</h2></summary>
  <ol>
    <li>
      <a href="#about-the-project">About the Project</a>
    </li>
    <li>
      <a href="#getting-started">Getting Started</a>
      <ul>
        <li><a href="#installation">Installation</a></li>
      </ul>
    </li>
    <li><a href="structure">Repo Structure</a>
      <ul>
        <li><a href="#directories">Top-Level Directories</li>
        <li><a href="#dependencies">Dependencies</li>
      </ul>
    </li>
    <li><a href="#functions">Functions</li>
      <ul>
        <li><a href="#core-functions">Core Functions</li>
        <ul>
          <li><a href="#fcn_Greedy_greedyPlanner">fcn_Greedy_greedyPlanner - Core function of the repo, uses "greedy" algorithm to perform path plan</li>
        </ul>
        <li><a href="#basic-support-functions">Helper Functions</li>
        <ul>
        </ul>
      </ul>
    <li><a href="#usage">Usage</a></li>
     <ul>
     <li><a href="#general-usage">General Usage</li>
     <li><a href="#examples">Examples</li>
     </ul>
    <li><a href="#license">License</a></li>
    <li><a href="#release-notes">Release notes</a></li>
    <li><a href="#contact">Contact</a></li>
  </ol>
</details>

***

<!-- ABOUT THE PROJECT -->
## About The Project

<!--[![Product Name Screen Shot][product-screenshot]](https://example.com)-->



* Inputs:
  * a cost graph, or cGraph which is an NxN matrix of costs to travel from (row) then to (column) one of N points within a map.
  * a table of the N points, whose last two rows are the start and the finish, in that order
* Outputs
  * the sequence of points that traverse from the start point to the finish point, and the length of that route.

The planner is quick and simple, but its route is not always the shortest one: demo 3 of the menu shows when.

<a href="#pathplanning_gridfreepathplanners_greedy">Back to top</a>

***

<!-- GETTING STARTED -->
## Getting Started

To get a local copy up and running follow these simple steps.

### Installation

1. Make sure to run MATLAB R2025b, the release this code is tested on; the demo script warns on any other release. It needs at least R2021a, because the demos use Name=Value inputs.

2. Clone the repo

   ```sh
   git clone https://github.com/ivsg-psu/PathPlanning_GridFreePathPlanners_Greedy
   ```

3. Run the main code in the root of the folder (script_demo_Greedy.m), this will download the required utilities for this code, unzip the zip files into a Utilities folder (.\Utilities), and update the MATLAB path to include the Utility locations. The first run needs an internet connection. Later runs check GitHub for newer releases of the libraries, and download only those; offline, the ones already installed are used. Note: to force the install to occur again, delete the Utilities directory and run script_demo_Greedy again.
4. Confirm it works! If the code works, script_demo_Greedy runs without errors, then opens a menu of demos in its own window. Click a demo (or type its number) to watch it; close the menu with its cross button or q.

<a href="#pathplanning_gridfreepathplanners_greedy">Back to top</a>

***

<!-- STRUCTURE OF THE REPO -->
### Directories

The following are the top level directories within the repository:
<ul>
 <li>/Data folder: This is the location where small data files are stored that are used by codes within this repo.</li>
 <li>/Documents folder: Descriptions of the functionality and usage of the various MATLAB functions and scripts in the repository.</li>
 <li>/DemoScripts folder: The demos that the menu of script_demo_Greedy runs. Each plays as panels a reader can step through, and is explained in Documents/Documentation_Greedy_DemoExplanation_&lt;topic&gt;.md.</li>
 <li>/Functions folder: The greedy planner, the functions that show the demos, and their test scripts.</li>
 <li>/Images folder: Images used by this README.md and by the documents in /Documents. Rules: Images/README_IMAGES.md.</li>
 <li>/Installer folder: Contains an automated installer function that connects the local MATLAB instance to GitHub repos, installing dependency libraries and setting up workspace path to access these dependent functions.</li>
 <li>/LargeData folder: For data files too large for GitHub. Not part of the repo (it is in .gitignore); there is none now.</li>
 <li>/Utilities folder: Created by the first run of script_demo_Greedy. Holds the dependencies, one folder per library, named by library and release date. Not part of the repo (it is in .gitignore).</li>
</ul>

<a href="#pathplanning_gridfreepathplanners_greedy">Back to top</a>

***

### Dependencies

* [Errata_Tutorials_DebugTools](https://github.com/ivsg-psu/Errata_Tutorials_DebugTools) - The DebugTools repo is used for the initial automated folder setup, and by script_test_all_functions and the old planner. The repo can be found at: <https://github.com/ivsg-psu/Errata_Tutorials_DebugTools>. This is automatically installed as the first repo by the auto-installer.

* [PathPlanning_MapTools_MapGenClassLibrary](https://github.com/ivsg-psu/PathPlanning_MapTools_MapGenClassLibrary) - the MapGen library functions that generate test maps. The repo can be found at: <https://github.com/ivsg-psu/PathPlanning_MapTools_MapGenClassLibrary>

* [PathPlanning_GridFreePathPlanners_VGraph](https://github.com/ivsg-psu/PathPlanning_GridFreePathPlanners_VGraph) - the VGraph library calculates the visibilty graph of a map: <https://github.com/ivsg-psu/PathPlanning_GridFreePathPlanners_VGraph>

* [PathPlanning_PathTools_PathClassLibrary](https://github.com/ivsg-psu/PathPlanning_PathTools_PathClassLibrary) - the Path library contains tools used to find intersections with line segments. The MapGen library uses them to make its maps. The repo can be found at: <https://github.com/ivsg-psu/PathPlanning_PathTools_PathClassLibrary>

The list is in the file dependencies.json at the root of the repo; its format is described in the [Errata_MATLAB_Templates](https://github.com/ivsg-psu/Errata_MATLAB_Templates) repo. Upon running the demonstration code, dependencies are automatically updated and installed in a folder called "Utilities" under the root folder.

<a href="#pathplanning_gridfreepathplanners_greedy">Back to top</a>

***

<!-- FUNCTION DEFINITIONS -->
## Functions

### Core Functions

#### fcn_Greedy_greedyPlanner

The function fcn_Greedy_greedyPlanner is the main code of this repo. It calculates a path through an obstacle field using the Greedy algorithm.

<pre align="center">
  <img src=".\Images\fcn_Greedy_greedyPlanner.png" alt="fcn_Greedy_greedyPlanner picture" width="400" height="300">
  <figcaption>Fig.1 - The function fcn_Greedy_greedyPlanner calculates a path through an obstacle field using the greedy algorithm.</figcaption>
  <!--font size="-2">Photo by <a href="https://unsplash.com/ko/@samuelchenard?utm_source=unsplash&utm_medium=referral&utm_content=creditCopyText">Samuel Chenard</a> on <a href="https://unsplash.com/photos/Bdc8uzY9EPw?utm_source=unsplash&utm_medium=referral&utm_content=creditCopyText">Unsplash</a></font -->
</pre>

<a href="#pathplanning_gridfreepathplanners_greedy">Back to top</a>

***

### Helper Functions

#### fcn_Greedy_demoPanels, fcn_Greedy_demoMenu and fcn_Greedy_demoIcon

These show the demos: the player that steps through a demo's panels, the menu window, and the icons on their buttons. They are copies from the Errata_MATLAB_Templates repo.

#### fcn_Greedy_greedyPlanner_OLD

The planner as it was before it was rewritten in November 2025, kept for comparison. It can hang on obstacles with a notch.

<a href="#pathplanning_gridfreepathplanners_greedy">Back to top</a>

***

<!-- USAGE EXAMPLES -->
## Usage
<!-- Use this space to show useful examples of how a project can be used.
Additional screenshots, code examples and demos work well in this space. You may
also link to more resources. -->

### General Usage

Each of the functions, except the old planner, has an associated test script, using the convention

```sh
script_test_fcn_fcnname
```

where fcnname is the function name as listed above.

As well, each of the functions includes a well-documented header that explains inputs and outputs. These are supported by MATLAB's help style so that one can type:

```sh
help fcn_fcnname
```

for any function to view function details.

<a href="#pathplanning_gridfreepathplanners_greedy">Back to top</a>

***

### Examples

1. Run the main script to set up the workspace and open the menu of demos:

   ```sh
   script_demo_Greedy
   ```

    This exercises the main function of this code. The demos are:

   | Demo | What it shows | Explained in |
   |---|---|---|
   | 1 | Plan a route around three obstacles, one choice at a time | [planRoute](Documents/Documentation_Greedy_DemoExplanation_planRoute.md) |
   | 2 | Plan a route through a field of many obstacles | [manyObstacles](Documents/Documentation_Greedy_DemoExplanation_manyObstacles.md) |
   | 3 | See when the greedy route is not the shortest | [notShortest](Documents/Documentation_Greedy_DemoExplanation_notShortest.md) |
   | 4 | Plan a route around an obstacle with a notch | [concaveObstacle](Documents/Documentation_Greedy_DemoExplanation_concaveObstacle.md) |
   | 5 | Compare the old and the new planner | [oldAndNew](Documents/Documentation_Greedy_DemoExplanation_oldAndNew.md) |

2. After running the main script to define the included directories for utility functions, one can then navigate to the Functions directory and run any of the functions or scripts there as well. All functions for this library are found in the Functions sub-folder. Run any of the various test scripts; each can work as a stand-alone script.

<a href="#pathplanning_gridfreepathplanners_greedy">Back to top</a>

***

<!-- LICENSE -->
## License

Distributed under the MIT License. See `LICENSE` for more information.

<a href="#pathplanning_gridfreepathplanners_greedy">Back to top</a>

***

## Release notes

This code is still in development (alpha testing). Releases are listed newest first. The notes of a release in progress are in the revision history of script_demo_Greedy.m, and move here when it is released.

### Greedy_v2026_12_24

2026_12_23 to 2026_12_24 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)

* Moved to IVSG template release v1.10
  * The libraries are listed in dependencies.json
  * A menu of demos, in DemoScripts, replaces the example that was in script_demo_Greedy. Each demo plays as panels a reader can step through, and has an explanation file in Documents
  * Running script_demo_Greedy no longer replaces text in the repo's files, or saves over the pictures in Images
* Added fcn_Greedy_demoMenu, fcn_Greedy_demoPanels, fcn_Greedy_demoIcon, copied from the Templates repo
* In fcn_Greedy_greedyPlanner
  * Input checks use MATLAB's own functions, not DebugTools
  * Plotting no longer stops with an error when there is no route
  * Routes and costs are unchanged

### Greedy_v2025_11_22

2025_11_22 by Sean Brennan, sbrennan@psu.edu

* In script_test_fcn_Greedy_greedyPlanner
  * Added non-convex test case
  * Shows that the Greedy algorithm works and that old version fails

### Greedy_v2025_11_21

2025_11_15 by Sean Brennan, sbrennan@psu.edu

* Created this demo script of core functions

2025_11_21 by Sean Brennan, sbrennan@psu.edu

* Updating rev lists
* confirmed greedyPlanner works at basic level

<a href="#pathplanning_gridfreepathplanners_greedy">Back to top</a>

***

<!-- CONTACT -->
## Contact

Sean Brennan - [sbrennan@psu.edu](sbrennan@psu.edu)

Project Link: [https://github.com/ivsg-psu/PathPlanning_GridFreePathPlanners_Greedy](https://github.com/ivsg-psu/PathPlanning_GridFreePathPlanners_Greedy)

<a href="#pathplanning_gridfreepathplanners_greedy">Back to top</a>

***

<!-- MARKDOWN LINKS & IMAGES -->
<!-- https://www.markdownguide.org/basic-syntax/#reference-style-links -->
