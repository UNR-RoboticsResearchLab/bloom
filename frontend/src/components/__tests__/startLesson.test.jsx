import React from "react";
import { render, screen } from "@testing-library/react";
import userEvent from "@testing-library/user-event";
import { MemoryRouter } from "react-router-dom";

import StartLessonDialog from "../StartLesson";
import LessonView from "../../pages/LessonView";
import { RobotPairingProvider } from "../../context/RobotPairingContext";
import { useApiClient } from "../../context/ApiClientContext";

jest.mock("../../context/ApiClientContext", () => ({ useApiClient: jest.fn() }));

const mockNavigate = jest.fn();
jest.mock("react-router-dom", () => ({
  ...jest.requireActual("react-router-dom"),
  useNavigate: () => mockNavigate,
}));

const LESSON_ID = "3f1c2b9a-0d4e-4c55-9a77-1e2f3a4b5c6d";
const STUDENTS = [
  { id: 41, studentId: "stu-leo", studentName: "Leo Martinez" },
  { id: 40, studentId: "stu-ava", studentName: "Ava Thompson" },
];
const LESSONS = [
  { id: LESSON_ID, title: "Final /s/ in CVC words" },
  { id: "9a8b7c6d-0000-4000-8000-000000000002", title: "/r/ blends warm-up" },
];

let api;
beforeEach(() => {
  localStorage.clear();
  mockNavigate.mockReset();
  api = {
    getStudents: jest.fn().mockResolvedValue(STUDENTS),
    getLessons: jest.fn().mockResolvedValue(LESSONS),
    startLessonSession: jest.fn().mockResolvedValue({}),
    joinSessionByCode: jest.fn().mockResolvedValue({ id: "sess-1" }),
    unpairRobot: jest.fn().mockResolvedValue({}),
    getLesson: jest.fn().mockResolvedValue({ ...LESSONS[0], steps: [] }),
    getLessonInteractions: jest.fn().mockResolvedValue([]),
    stopLesson: jest.fn().mockResolvedValue({}),
  };
  useApiClient.mockReturnValue(api);
});

function pairRobotBeforeRender() {
  localStorage.setItem("pairedSessionId", "sess-1");
  localStorage.setItem("pairedRobotCode", "BLM-4821");
}

function renderDialog(props = {}) {
  return render(
    <RobotPairingProvider>
      <StartLessonDialog onClose={jest.fn()} {...props} />
    </RobotPairingProvider>
  );
}

describe("StartLessonDialog", () => {
  it("keeps Start disabled and says what's missing until a student, a lesson and a robot are ready", async () => {
    const user = userEvent.setup();
    renderDialog();

    expect(screen.getByRole("dialog", { name: "Start a lesson" })).toHaveAttribute("aria-modal", "true");
    await screen.findByRole("option", { name: "Ava Thompson" });

    const start = screen.getByRole("button", { name: "Start lesson" });
    expect(start).toBeDisabled();
    expect(screen.getByText("To start, choose a student, choose a lesson and pair a robot.")).toBeInTheDocument();

    await user.selectOptions(screen.getByLabelText("Student"), "Ava Thompson");
    await user.selectOptions(screen.getByLabelText("Lesson"), "Final /s/ in CVC words");
    expect(screen.getByText("To start, pair a robot.")).toBeInTheDocument();
    expect(start).toBeDisabled();

    await user.type(screen.getByLabelText("Robot code"), "BLM-4821");
    await user.click(screen.getByRole("button", { name: "Pair" }));

    expect(api.joinSessionByCode).toHaveBeenCalledWith("BLM-4821");
    expect(await screen.findByText("Robot BLM-4821 paired")).toBeInTheDocument();
    expect(start).toBeEnabled();
    expect(api.startLessonSession).not.toHaveBeenCalled();
  });

  it("shows a pairing error in place when the code is wrong", async () => {
    const user = userEvent.setup();
    api.joinSessionByCode.mockRejectedValue(new Error("HTTP 404: not found"));
    renderDialog();

    await user.type(screen.getByLabelText("Robot code"), "WRONG");
    await user.click(screen.getByRole("button", { name: "Pair" }));

    expect(await screen.findByRole("alert")).toHaveTextContent("That code didn't pair.");
    expect(screen.getByLabelText("Robot code")).toBeInTheDocument();
  });

  it("starts a prefilled lesson on the robot before opening the session screen", async () => {
    const user = userEvent.setup();
    pairRobotBeforeRender();
    const onClose = jest.fn();
    renderDialog({ initialLesson: LESSONS[0], onClose });

    await screen.findByRole("option", { name: "Ava Thompson" });
    expect(screen.getByLabelText("Lesson")).toHaveDisplayValue("Final /s/ in CVC words");
    expect(screen.getByLabelText("Student")).toHaveFocus();

    await user.selectOptions(screen.getByLabelText("Student"), "Ava Thompson");
    await user.click(screen.getByRole("button", { name: "Start lesson" }));

    expect(api.startLessonSession).toHaveBeenCalledWith("sess-1", LESSON_ID, "stu-ava");
    expect(mockNavigate).toHaveBeenCalledWith("/lesson-view", {
      state: {
        lesson: LESSONS[0],
        student: { id: "stu-ava", fullName: "Ava Thompson", name: "Ava Thompson" },
        alreadyStarted: true,
      },
    });
    expect(onClose).toHaveBeenCalled();
  });

  it("prefills the student from a student's page", async () => {
    pairRobotBeforeRender();
    renderDialog({ initialStudentId: "stu-leo" });

    await screen.findByRole("option", { name: "Leo Martinez" });
    expect(screen.getByLabelText("Student")).toHaveDisplayValue("Leo Martinez");
    expect(screen.getByLabelText("Lesson")).toHaveFocus();
    expect(screen.getByText("To start, choose a lesson.")).toBeInTheDocument();
  });

  it("stays open with an explanation when the robot rejects the start", async () => {
    const user = userEvent.setup();
    pairRobotBeforeRender();
    api.startLessonSession.mockRejectedValue(new Error("HTTP 404: session not found"));
    renderDialog({ initialLesson: LESSONS[0], initialStudentId: "stu-ava" });

    await screen.findByRole("option", { name: "Ava Thompson" });
    await user.click(screen.getByRole("button", { name: "Start lesson" }));

    expect(await screen.findByRole("alert")).toHaveTextContent("Robot BLM-4821 didn't accept the lesson.");
    expect(mockNavigate).not.toHaveBeenCalled();
    expect(screen.getByRole("button", { name: "Start lesson" })).toBeEnabled();
  });
});

describe("LessonView start", () => {
  function renderLessonView(state) {
    return render(
      <MemoryRouter initialEntries={[{ pathname: "/lesson-view", state }]}>
        <RobotPairingProvider>
          <LessonView />
        </RobotPairingProvider>
      </MemoryRouter>
    );
  }

  const state = {
    lesson: LESSONS[0],
    student: { id: "stu-ava", fullName: "Ava Thompson" },
  };

  it("says so instead of failing silently when no robot is paired", async () => {
    renderLessonView(state);

    expect(await screen.findByRole("alert")).toHaveTextContent("No robot is paired");
    expect(screen.getByText("Lesson not started")).toBeInTheDocument();
    expect(screen.getByRole("button", { name: "Pair a robot and start" })).toBeInTheDocument();
    expect(api.startLessonSession).not.toHaveBeenCalled();
  });

  it("does not start the lesson twice when the dialog already started it", async () => {
    pairRobotBeforeRender();
    renderLessonView({ ...state, alreadyStarted: true });

    expect(await screen.findByText("Lesson In Progress")).toBeInTheDocument();
    expect(api.getLesson).toHaveBeenCalledWith(LESSON_ID);
    expect(api.startLessonSession).not.toHaveBeenCalled();
  });

  it("shows the failure and unpairs when the robot rejects the start", async () => {
    pairRobotBeforeRender();
    api.startLessonSession.mockRejectedValue(new Error("HTTP 404: session not found"));
    renderLessonView(state);

    expect(await screen.findByRole("alert")).toHaveTextContent("The robot didn't accept the lesson.");
    expect(api.startLessonSession).toHaveBeenCalledWith("sess-1", LESSON_ID, "stu-ava");
    expect(localStorage.getItem("pairedSessionId")).toBeNull();
  });
});
