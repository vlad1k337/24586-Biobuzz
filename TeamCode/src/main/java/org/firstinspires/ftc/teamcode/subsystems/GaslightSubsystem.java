package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.misc.Alliance;

import java.util.ArrayList;
import java.util.List;

public class GaslightSubsystem {
    private final Limelight3A limelight;

    private final List<Integer> redTags  = new ArrayList<>(List.of(30, 31, 32, 33, 34, 35, 36, 37));
    private final List<Integer> blueTags = new ArrayList<>(List.of(38, 39, 40, 41, 42, 43, 44, 45));

    public GaslightSubsystem(HardwareMap hardwareMap)
    {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        limelight.pipelineSwitch(0);
        limelight.setPollRateHz(30);
        limelight.start();
    }

    public void start()
    {
        limelight.start();
    }

    public void stop()
    {
        limelight.stop();
    }

    public boolean canSeeApriltag(Alliance alliance)
    {
        LLResult result = limelight.getLatestResult();

        if (result != null && result.isValid()) {
            List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();

            // array is empty, no apriltags seen
            if(fiducials.isEmpty())
            {
                return false;
            }

            boolean hasRed  = false;
            boolean hasBlue = false;
            for(LLResultTypes.FiducialResult r : fiducials)
            {
                if(redTags.contains(r.getFiducialId()))
                {
                    hasRed = true;
                }

                if(blueTags.contains(r.getFiducialId()))
                {
                    hasBlue = true;
                }
            }

            if(alliance == Alliance.RED)
            {
                // make sure only red tags are seen
                return hasRed && !hasBlue;
            }

            if(alliance == Alliance.BLUE)
            {
                // make sure only blue tags are seen
                return hasBlue && !hasRed;
            }
        }

        return false;
    }
}
