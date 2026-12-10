@echo off
setlocal
cd /d "%~dp0.."
set "OUT=build\surface-regression"
if not exist "%OUT%" mkdir "%OUT%"
set "SRC=src\main\java\com\vavin\vl53live"
javac -encoding UTF-8 -d "%OUT%" "%SRC%\EdgeRefinement.java" "%SRC%\SurfaceAtlas.java" "%SRC%\FinalRetopology.java" "%SRC%\WaveFilter.java" "%SRC%\SpikeFilter.java" "%SRC%\MeshDetail.java" "%SRC%\StableMesh.java" "%SRC%\MeshUnify.java" "%SRC%\MeshExport.java" "%SRC%\SensorExtrinsics.java" "%SRC%\PlaneMap.java" "%SRC%\ZoneGeometry.java" "%SRC%\NeuralFusion.java" "%SRC%\PhotoMesh.java" "%SRC%\DepthFrame.java" "%SRC%\DepthQuality.java" "%SRC%\PoseGate.java" "%SRC%\ScanMap.java" "%SRC%\CoverageMap.java" "%SRC%\CoverageProjector.java" "%SRC%\SurfaceMesh.java" "%SRC%\SurfaceRefinement.java" "%SRC%\SeamJoin.java" "%SRC%\HoleFill.java" "%SRC%\MeshPolish.java" "%SRC%\PlanarMeshRefine.java" "%SRC%\DepthFusion.java" "%SRC%\RawScan.java" "%SRC%\FullPhotoGate.java" "tests\SurfaceRegression.java" "tests\CaptureRegression.java" "tests\RawWriterRegression.java"
if errorlevel 1 exit /b 1
java -cp "%OUT%" com.vavin.vl53live.SurfaceRegression
if errorlevel 1 exit /b 1
java -cp "%OUT%" com.vavin.vl53live.CaptureRegression
if errorlevel 1 exit /b 1
java -cp "%OUT%" com.vavin.vl53live.RawWriterRegression
exit /b %errorlevel%
