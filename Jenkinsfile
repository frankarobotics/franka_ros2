#!groovy

@Library('fe-gitlab-pipeline-steps@lts-2.2') _commonLib
@Library('sysintegrationtest-pipeline-lib') _sysintegrationtestLib
@Library('moctrl-pipeline-lib@main') _moctrlLib
import de.franka.jenkins.FePipelineOptionDefaults

pipeline {

  agent {
    node {
      // Note: robot-rt-test-agent's are workstations with a 6-core CPU.
      //       Core 0 is reserved for the NIC IRQs (motivated by improving network latency for real-time
      //       communication). Further measures (i.a. kernel command line options) keep cores 1-3 as
      //       disturbance-free as possible for the real-time threads; the docker containers are confined
      //       to cores 1-5 via cpuset (see franka_ros2/.ci/controllers.ci.yaml and
      //       franka_smoke_tests/scripts/run_hardware_tests.sh for the core layout).
      //       Since the described settings are quite specific, we use a dedicated label for agents which have them.
      label 'robot-rt-test-agent_franka-ros2-spec'
    }
  }

  parameters {
    string(name: 'libfrankaRepoUrl',
           defaultValue: 'ssh://git@gitlab.franka.de/frankadev/moctrl/libfranka.git',
           description: 'SSH URL to clone libfranka')

    string(name: 'libfrankaBranch',
           defaultValue: 'main',
           description: 'Branch or tag to checkout for libfranka.')

    string(name: 'frankaDescriptionRepoUrl',
           defaultValue: 'ssh://git@gitlab.franka.de/frankadev/moctrl/franka_description.git',
           description: 'SSH URL to clone franka_description.')

    string(name: 'frankaDescriptionBranch',
           defaultValue: '2.9.0',
           description: 'Branch or tag to checkout for franka_description.')

    string(name: 'rcuArtifactName',
           defaultValue: 'main',
           description: 'RCU branch or version to deploy to the robot before hardware smoke tests (defaults to main).')

    booleanParam(name: 'executeHardwareTestsOnRobot',
           defaultValue: true,
           description: "Run the franka_ros2 tests on the real hardware")

    booleanParam(name: 'executeGazeboTests',
           defaultValue: true,
           description: "Run Gazebo simulation tests (headless, no GPU required)")

    string(name: "robot",
            defaultValue: "autocell-fp3-gripper-movable",
            description: "The static IP of the robot to run tests onto")
  }

  options {
    gitLabConnection(FePipelineOptionDefaults.GITLAB_CONNECTION)
    buildDiscarder(logRotator(
      numToKeepStr: FePipelineOptionDefaults.BUILD_DISCARDER.numToKeepStr,
      daysToKeepStr: FePipelineOptionDefaults.BUILD_DISCARDER.daysToKeepStr,
      artifactNumToKeepStr: FePipelineOptionDefaults.BUILD_DISCARDER.artifactNumToKeepStr,
      artifactDaysToKeepStr: FePipelineOptionDefaults.BUILD_DISCARDER.artifactDaysToKeepStr
    ))
    // Since the robot IP is used both in stage 'Build' and in stage 'Hardware Test', the lock is taken already that
    // early. If this would not be needed for 'Build', acquiring the lock only in 'Hardware Test' would be possible
    // as well.
    lock label: params.robot != null ? "${params.robot}" : '', quantity: 1, variable: "ROBOT_IP"
  }

  environment {
    // ccache: persistent compiler cache shared across builds on the same agent.
    // It lives in the Jenkins user's home on the agent (outside the workspace,
    // which cleanWs wipes after each build) and is mounted into the build
    // container (see stage 'Build'). CCACHE_MAXSIZE is sized so that
    // concurrently active branches don't evict each other's entries.
    CCACHE_DIR = '/ccache'
    CCACHE_MAXSIZE = '20G'
  }
  stages {
    stage('Get Ready') {
      options { skipDefaultCheckout true }
      steps {
        script{
          checkParameters()
          cleanWs()
        }
        // Create the agent-local ccache directory on the host. The path must match the mount in stage 'Build'.
        sh 'mkdir -p /home/jenkins/ccache/franka_ros2'
        checkout([
            $class: 'GitSCM',
            branches: scm.branches,
            userRemoteConfigs: scm.userRemoteConfigs,
            extensions: [
                [$class: 'RelativeTargetDirectory', relativeTargetDir: 'src'] // needed to put everything under src as expected by colcon/rosdep
            ]
        ])
        script {
          currentBuild.displayName = "[libfranka: ${params.libfrankaBranch}, franka_description: ${params.frankaDescriptionBranch}]"
        }
      }
    }

    stage('Fetch Dependencies') {
      options { skipDefaultCheckout true }
      steps {
        sh 'echo "=== Workspace structure ===" && ls -la'
        dir('src') {
          script {

            def repos = readYaml file: 'dependency.repos'
            def repoMap = repos?.repositories ?: [:]

            // Clone/update all 3rd party dependencies 
            repoMap.each {repoName, cfg ->
              def url = cfg.url 
              def version = cfg.version ?: 'main'
              if (repoName != 'libfranka' && repoName != 'franka_description'){
                sh """
                  if [ -d ${repoName} ]; then
                    cd ${repoName}
                    git checkout ${version}
                    git pull
                    cd ..
                  else
                    git clone --depth 1 --branch ${version} ${url} ${repoName}
                  fi
                """
              }
            }

            sshagent(['git_ssh']){
            sh """

              if [ -d "libfranka" ]; then
                cd libfranka 
                git fetch --all --tags
                git checkout ${params.libfrankaBranch}
                git symbolic-ref -q HEAD >/dev/null && git pull || true
                cd ..
              else
                git clone --branch ${params.libfrankaBranch} ${params.libfrankaRepoUrl}
                cd libfranka 
                git config submodule.common.url ssh://git@gitlab.franka.de/frankadev/moctrl/libfranka-common.git
                git submodule update --init --recursive --depth 1 
                cd ..
              fi

              if [ -d "franka_description" ]; then
                cd franka_description
                git fetch --all --tags
                git checkout ${params.frankaDescriptionBranch}
                git symbolic-ref -q HEAD >/dev/null && git pull || true
                cd ..
              else
                git clone --depth 1 --branch ${params.frankaDescriptionBranch} ${params.frankaDescriptionRepoUrl}
              fi
              """
            }
          }
          sh 'echo "=== src structure ===" && ls -la'
        }
      }
    }

    stage('Build') {
      options { skipDefaultCheckout true }
      agent {
        dockerfile {
          dir 'src'
          reuseNode true
          // Persistent, agent-local ccache directory in the Jenkins user's home.
          args '-v /home/jenkins/ccache/franka_ros2:/ccache'
        }
      }
      steps {
        sh '''
          . /opt/ros/$ROS_DISTRO/setup.sh
          echo "=== Workspace structure ===" && ls -la
          # Fall back to pass-through mode if the cache dir is not provisioned or
          # not writable, so cache setup issues never fail the build.
          if [ -w "${CCACHE_DIR}" ]; then
            # Note: stats are shared with concurrent builds on the same agent.
            ccache --zero-stats
          else
            echo "WARNING: ${CCACHE_DIR} not writable (expected to be created by" \
                 "stage 'Get Ready'); building without ccache"
            export CCACHE_DISABLE=1
          fi
          colcon build \
            --base-paths src \
            --cmake-args -DCMAKE_BUILD_TYPE=Release \
                         -DCMAKE_EXPORT_COMPILE_COMMANDS=ON  \
                         -DCHECK_TIDY=ON \
                         -DBUILD_TESTS=OFF \
                         -DBUILD_TESTING=ON  \
                         -DCMAKE_C_COMPILER_LAUNCHER=ccache \
                         -DCMAKE_CXX_COMPILER_LAUNCHER=ccache \
                         -DROBOT_IP=$ROBOT_IP
          ccache --show-stats || true
        '''
      }
    }

    // Run the unit tests (no hardware or Gazebo tests)
    stage('Test') {
      options { skipDefaultCheckout true }
      agent {
        dockerfile {
          dir 'src'
          reuseNode true
        }
      }
      steps {
        sh '''
          . install/setup.sh
          colcon test \
            --base-paths src \
            --packages-select-regex '^(franka_|mobile_fr3_duo)' \
            --packages-skip franka_gazebo_bringup \
            --event-handlers console_direct+ \
            --ctest-args --exclude-regex 'test_hardware|test_gazebo_.*_controllers'
          colcon test-result --verbose
        '''
      }
      post {
        always {
          junit 'build/**/test_results/**/*.xml'
        }
      }
    }

    // Gazebo simulation tests (headless, blocking gate)
    stage('Gazebo Tests') {
      when { expression { params.executeGazeboTests != false } }
      options { skipDefaultCheckout true }
      agent {
        dockerfile {
          dir 'src'
          reuseNode true
        }
      }
      steps {
        sh '''
          . install/setup.sh
          # gz-transport multicast discovery is unreliable inside containers;
          # force discovery over loopback so the spawner/bridge find the sim.
          export GZ_IP=127.0.0.1
          colcon test --executor sequential \
            --base-paths src \
            --packages-select franka_gazebo_bringup franka_smoke_tests \
            --event-handlers console_direct+ \
            --ctest-args --tests-regex test_gazebo \
            --return-code-on-test-failure
          colcon test-result --verbose
        '''
      }
      post {
        always {
          // Do not allow empty results: if the stage ran but produced no XML
          // (e.g. the sim never launched), surface it rather than passing green.
          junit allowEmptyResults: false, testResults: 'build/franka_gazebo_bringup/**/test_results/**/*.xml, build/franka_smoke_tests/**/test_results/**/*test_gazebo*.xml'
        }
      }
    }

    stage("Hardware Test"){
      when { expression { params.executeHardwareTestsOnRobot != false } }
      options { skipDefaultCheckout true }
      agent { 
        dockerfile {
          dir 'src'
          reuseNode true
          args '--network host ' +
               '--cap-add=SYS_NICE ' +
               '--cap-add=SYS_RESOURCE ' +
               '--cap-add=IPC_LOCK ' +
               '--ulimit rtprio=99 ' +
               '--ulimit rttime=-1 ' +
               '--ulimit memlock=5905580032 ' +
               '--security-opt=seccomp=unconfined '
        }
      }
      environment {
        FRANKA_HW_TEST_CONTROLLER_RUN_SEC = '5'
      }

      steps {
        script {
          moctrlCheckAndInitAgentCapabilities('robot-known-hosts' /* knownHostsFileId */, true /* checkRealTimeCapabilities */)

          sh 'find . -maxdepth 1 -name "*.ipk" -type f -print -delete'

          def jenkinsFolderId = "robot-control-fp3-fr3"
          def packageName = "opkg-mc7-5x"

          def requestedRcuBranch = (params.rcuArtifactName ?: 'main').trim()
          if (requestedRcuBranch != 'main') {
            moctrlDownloadArtifacts(packageName, jenkinsFolderId, "rcu_project", [
                [name: requestedRcuBranch.replace("/", " :: "), failIfNotFound: true]
            ])
          } else {
            moctrlDownloadArtifacts(packageName, jenkinsFolderId, "rcu_project", [
                [name: "${env.BRANCH_NAME}".replace("/", " :: "), failIfNotFound: false],
                [name: "main", failIfNotFound: true]
            ])
          }

          sshagent(['robot_ssh']){
            echo "Checking connectivity to Master Controller and deploying RCU..."
            moctrlEnsureRobotReadyForTesting(env.ROBOT_IP, [checkRtCommunication: true])

            def rbkBinFiles = sh(script: 'find . -maxdepth 1 -name "rbk-bin*.ipk" -type f', returnStdout: true).trim()
            def paramFiles = sh(script: 'find . -maxdepth 1 -name "robot-control-parameters*.ipk" -type f', returnStdout: true).trim()
            if (rbkBinFiles.isEmpty() || paramFiles.isEmpty()) {
              error("Missing RCU .ipk artifacts to deploy (rbk-bin: '${rbkBinFiles}', robot-control-parameters: '${paramFiles}').")
            }
            def ipkFiles = "${rbkBinFiles}\n${paramFiles}"
            echo "Found IPK files: ${ipkFiles}"
            moctrlDeploy(env.ROBOT_IP, ipkFiles.split('\n').collect())
            moctrlEnsureRobotReadyForTesting(env.ROBOT_IP, [checkRtCommunication: true])
            sh '''
              mkdir -p build/franka_smoke_tests
              {
                echo "=== Deployed RCU Artifact Metadata ==="
                for ipk in rbk-bin*.ipk robot-control-parameters*.ipk; do
                  if [ -f "$ipk" ]; then
                    echo "--- $ipk ---"
                    sha256sum "$ipk"
                    dpkg-deb -f "$ipk" || true
                  fi
                done
              } | tee build/franka_smoke_tests/deployed_rcu_version.txt
              find . -maxdepth 1 -name "*.ipk" -type f -delete
            '''
          }

          withCredentials([usernamePassword(credentialsId: 'robot_username_password', usernameVariable: 'FRANKA_USER', passwordVariable: 'FRANKA_PASSWORD')])
          {
            // Start the single-session hardware test suite on the freshly deployed RCU;
            // any failure fails the stage and build directly without retry masking.
            sh '''
              . install/setup.sh
              ./src/franka_smoke_tests/scripts/run_hardware_tests.sh "${ROBOT_IP}"
            '''
          }
        }
      }
      post {
        always {
          script {
            sshagent(credentials: ['robot_ssh']) {
              // Note: Even if releasing the robot control is trapped in the run_hardware_tests.sh script, it might
              //   happen, that not all API calls are executed, if the job is aborted. For this some extra, (forced)
              //   cleanup is considered here.
              echo "(Try to) ensure that the control token is released."
              sleep 2 // If the the run_hardware_tests.sh script has been terminated in the middle of teardown, it
                      // might cause issues to try (forcefully) to release the control token immediately.
              moctrlRobotForceControlTokenRelease(env.ROBOT_IP, true /* bestEffort */)
              // Note: The cleanup implicitly reboots the robot (which is not awaited).
              moctrlCleanupOverlays(env.ROBOT_IP, true /* bestEffort */, false /* awaitRobotOperational */)
            }
          }
          archiveArtifacts artifacts: 'build/franka_smoke_tests/deployed_rcu_version.txt', allowEmptyArchive: true
          junit allowEmptyResults: false, testResults: 'build/franka_smoke_tests/**/test_results/**/*test_hardware*.xml'
        }
      }
    }
  }
  post {
      always {
          script {
              cleanWs()
          }
      }
   }
}
