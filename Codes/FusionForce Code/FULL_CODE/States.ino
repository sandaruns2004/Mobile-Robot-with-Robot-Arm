void handle_states(){
  switch(robostate){
    case START:
      motorsForwardPWM(baseSpeedA,baseSpeedB);
      delay(300);
      robostate = TASK_1_LINE_FOLLOW;
    
    case TASK_1_LINE_FOLLOW:
      if(isJunction()) robostate = HANDLE_JUNCTION;
      if (middleultra < 20) robostate = TASK_1_PICK_BOX;
      if (detectDashedLine()) robostate = TASK_2;
      else { followLineStep(); }
      break;
    
    case TASK_1_PICK_BOX:{
      motorsStop();
      pickBox();

      int detectedColor = detectBoxColor();

      if (!gotRed && detectedColor == RED_COLOR) {
        storeRedBox();
        gotRed = true;
      } else if (!gotBlue && detectedColor == BLUE_COLOR) {
        storeBlueBox();
        gotBlue = true;
      }

      carryingBox = 0;

      robostate = TASK_1_LINE_FOLLOW; // continue following line
      break;
    }

    case CIRCULAR_CHAMBER_NAVIGATION:
      motorsForwardPWM(50,50); // rotate slowly to find branch line
      if (digitalSum > 0) { // branch line found
        if (carryingBox == RED_COLOR) motorsTurnLeftInPlace(50);
        else if (carryingBox == BLUE_COLOR) motorsTurnRightInPlace(50);
        robostate = TASK_1_FIND_DROPZONE;
      }
      break;
    
    case TASK_1_FIND_DROPZONE:{
      followLineStep();
      int zoneColor = detectGroundColor();

      if(zoneColor == RED_ZONE && gotRed) robostate = TASK_1_DROP_BOX;
      if(zoneColor == BLUE_ZONE && gotBlue) robostate = TASK_1_DROP_BOX;
      break;
    }
    
    case TASK_1_DROP_BOX:
      motorsStop();

      // Align to center of 6x6 cm socket before dropping
      while(!colorAligned()) {
        motorsForwardPWM(50,50);
      }
      motorsStop();

      dropBox();

      if (!gotRed) robostate = TASK_1_FIND_DROPZONE;
      else if (!gotBlue) robostate = TASK_1_FIND_DROPZONE;
      else robostate = TASK_1_RETURN_TO_LINE;
      break;
    
    case HANDLE_JUNCTION:
      handleLeftHandRule(); // sets TURN_LEFT, TURN_RIGHT, U_TURN if needed
      robostate = FOLLOW_LINE;
      break;
    
    case TASK_3_MOVE_CENTER:
      centerBetweenWalls();

      if(abs(leftultra - rightultra) > sideThreshold && middleultra < frontThreshold){
        motorsStop();
        robostate = TASK_3_TURN_RIGHT_90;
      }
      else if(abs(leftultra - rightultra) > sideThreshold){
        robostate = TASK_3_TURN_INTO_BRANCH;
      }
      break;
    
    case TASK_3_TURN_RIGHT_90:
        doRightTurn_MPU();                 // uses MPU turn (not conflicting)
        motorsForwardPWM(baseSpeedA,baseSpeedB);
        delay(100);
        robostate = TASK_3_MOVE_CENTER;
        break;
    
    case TASK_3_TURN_INTO_BRANCH:
      if(turnPattern[turnIndex] == RIGHT_TURN)
          doRightTurn_MPU();
      else
          doLeftTurn_MPU();

      motorsForwardPWM(baseSpeedA, baseSpeedB);
      delay(100);

      robostate = TASK_3_SEARCH_BALL;
      break;
    
    case TASK_3_SEARCH_BALL:
      centerBetweenWalls();

      if(middleultra < frontThreshold) {
          motorsStop();
          robostate = TASK_3_PICK_BALL;
      }
      break;
    
    case TASK_3_PICK_BALL:
      pickBall();
      robostate = TASK_3_U_TURN;
      break;
    
    case TASK_3_U_TURN:
      doUTurn_MPU();
      robostate = TASK_3_RETURN_TO_PATH;
      break;
    
    case TASK_3_RETURN_TO_PATH:
      centerBetweenWalls();

      if(leftultra > frontThreshold && rightultra > frontThreshold) {
          motorsStop();
          robostate = TASK_3_TURN_OUT_OF_BRANCH;
      }
      break;
    
    case TASK_3_TURN_OUT_OF_BRANCH:
      if(turnPattern[turnIndex] == RIGHT_TURN)
          doRightTurn_MPU();
      else
          doLeftTurn_MPU();

      turnIndex++;

      if(turnIndex >= 5)
          robostate = TASK_3_EXIT;   // final exit
      else
          robostate = TASK_3_MOVE_CENTER;
      break;
    
    case TASK_3_EXIT:
      motorsForwardPWM(baseSpeedA, baseSpeedB);
      delay(200);
      robostate = TASK_3_MOVE_CENTER;
      break;

    case TURN_LEFT: doLeftTurn_MPU(); robostate = FOLLOW_LINE; break;
    case TURN_RIGHT: doRightTurn_MPU(); robostate = FOLLOW_LINE; break;
    case U_TURN: doUTurn_MPU(); robostate = FOLLOW_LINE; break;
    case STOPPED: motorsStop(); break;
  }
}