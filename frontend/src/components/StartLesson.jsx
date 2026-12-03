// StartLesson.jsx
// The one way to start a lesson: pick a student and a lesson, and make sure a
// robot is paired, all in one place. Shown inline on the SLP dashboard
// (StartLessonCard) and as a dialog from a student's page or a lesson's page
// (StartLessonDialog), with that field already filled in.
//
// The lesson is started on the robot here, before navigating to /lesson-view,
// so a missing or stale pairing shows up where the SLP can fix it rather than
// on a session screen that silently does nothing. LessonView is told through
// `alreadyStarted` not to start it a second time.

import React, { useEffect, useId, useMemo, useState } from "react";
import { useNavigate } from "react-router-dom";
import Modal from "./ui/Modal";
import { useApiClient } from "../context/ApiClientContext";
import { useRobotPairing } from "../context/RobotPairingContext";
import { getSession } from "../utils/auth";

const LABEL = "block text-sm font-medium text-gray-700";
const CONTROL =
  "block w-full rounded-md border border-gray-300 bg-white px-3 py-2 text-sm text-gray-900 focus:border-indigo-600 focus:outline-none focus:ring-1 focus:ring-indigo-600";
const PRIMARY =
  "rounded-md bg-indigo-600 px-4 py-2 text-sm font-semibold text-white hover:bg-indigo-700 focus:outline-none focus-visible:ring-2 focus-visible:ring-indigo-600 focus-visible:ring-offset-2 disabled:cursor-not-allowed disabled:bg-gray-200 disabled:text-gray-500";
const SECONDARY =
  "rounded-md border border-gray-300 bg-white px-4 py-2 text-sm font-semibold text-gray-700 hover:bg-gray-50 focus:outline-none focus-visible:ring-2 focus-visible:ring-indigo-600 focus-visible:ring-offset-2 disabled:cursor-not-allowed disabled:text-gray-400";

const lessonIdOf = (lesson) => {
  const id = lesson?.id ?? lesson?.Id;
  return id == null ? "" : String(id);
};
const lessonTitleOf = (lesson) => lesson?.title ?? lesson?.Title ?? "Untitled lesson";

function normalizeStudents(data) {
  return (Array.isArray(data) ? data : [])
    .map((client) => {
      const id = client?.studentId ?? client?.StudentId;
      const fullName = client?.studentName ?? client?.StudentName ?? "Unnamed student";
      return id == null ? null : { id: String(id), fullName, name: fullName };
    })
    .filter(Boolean)
    .sort((a, b) => a.fullName.localeCompare(b.fullName));
}

function normalizeLessons(data, initialLesson) {
  const list = Array.isArray(data) ? [...data] : [];
  const initialId = lessonIdOf(initialLesson);
  if (initialId && !list.some((l) => lessonIdOf(l) === initialId)) list.push(initialLesson);
  return list.filter((l) => lessonIdOf(l)).sort((a, b) => lessonTitleOf(a).localeCompare(lessonTitleOf(b)));
}

function toSentence(items) {
  if (items.length <= 1) return items.join("");
  return `${items.slice(0, -1).join(", ")} and ${items[items.length - 1]}`;
}

function RobotField() {
  const { isPaired, robotCode, pair, unpair } = useRobotPairing();
  const [code, setCode] = useState("");
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState("");
  const inputId = useId();

  async function handlePair() {
    if (!code.trim() || busy) return;
    setBusy(true);
    setError("");
    try {
      await pair(code);
      setCode("");
    } catch (err) {
      console.error("Failed to pair robot:", err);
      setError("That code didn't pair. Check the code on the robot's screen and try again.");
    } finally {
      setBusy(false);
    }
  }

  async function handleUnpair() {
    setBusy(true);
    setError("");
    try {
      await unpair();
    } finally {
      setBusy(false);
    }
  }

  if (isPaired) {
    return (
      <div>
        <p className={LABEL}>Robot</p>
        <div className="mt-1 flex items-center justify-between gap-3 rounded-md bg-green-50 px-3 py-2">
          <span className="flex items-center gap-2 text-sm font-medium text-green-800">
            <span className="h-2 w-2 shrink-0 rounded-full bg-green-600" aria-hidden="true" />
            {robotCode ? `Robot ${robotCode} paired` : "Robot paired"}
          </span>
          <button
            type="button"
            onClick={handleUnpair}
            disabled={busy}
            className="rounded px-1 text-sm font-semibold text-green-800 hover:underline focus:outline-none focus-visible:ring-2 focus-visible:ring-green-700 disabled:opacity-60"
          >
            {busy ? "Unpairing…" : "Unpair"}
          </button>
        </div>
      </div>
    );
  }

  return (
    <div>
      <label htmlFor={inputId} className={LABEL}>
        Robot code
      </label>
      <div className="mt-1 flex gap-2">
        <input
          id={inputId}
          value={code}
          onChange={(e) => setCode(e.target.value)}
          onKeyDown={(e) => {
            if (e.key === "Enter") {
              e.preventDefault();
              handlePair();
            }
          }}
          placeholder="Code on the robot's screen"
          autoComplete="off"
          className={CONTROL}
        />
        <button type="button" onClick={handlePair} disabled={busy || !code.trim()} className={SECONDARY}>
          {busy ? "Pairing…" : "Pair"}
        </button>
      </div>
      {error && (
        <p role="alert" className="mt-1 text-sm text-red-700">
          {error}
        </p>
      )}
    </div>
  );
}

export function StartLessonPanel({ initialLesson = null, initialStudentId = null, layout = "dialog", onCancel, onStarted }) {
  const api = useApiClient();
  const navigate = useNavigate();
  const { isPaired, sessionId, robotCode } = useRobotPairing();
  const studentSelectId = useId();
  const lessonSelectId = useId();

  const [students, setStudents] = useState(null);
  const [lessons, setLessons] = useState(null);
  const [loadError, setLoadError] = useState("");
  const [studentId, setStudentId] = useState(initialStudentId == null ? "" : String(initialStudentId));
  const [lessonId, setLessonId] = useState(lessonIdOf(initialLesson));
  const [starting, setStarting] = useState(false);
  const [startError, setStartError] = useState("");
  // Focus lands on the first thing left to choose (read by ui/Modal on open).
  const [autofocus] = useState(() => (!studentId ? "student" : !lessonId ? "lesson" : "start"));

  useEffect(() => {
    let mounted = true;
    Promise.allSettled([api.getStudents(), api.getLessons()]).then(([studentRes, lessonRes]) => {
      if (!mounted) return;
      setStudents(studentRes.status === "fulfilled" ? normalizeStudents(studentRes.value) : []);
      setLessons(lessonRes.status === "fulfilled" ? normalizeLessons(lessonRes.value, initialLesson) : normalizeLessons([], initialLesson));
      const failed = [studentRes.status === "rejected" && "students", lessonRes.status === "rejected" && "lessons"].filter(Boolean);
      if (failed.length) {
        console.error("Failed to load start-lesson options:", studentRes.reason ?? lessonRes.reason);
        setLoadError(`Couldn't load your ${toSentence(failed)}. Reload the page to try again.`);
      }
    });
    return () => {
      mounted = false;
    };
    // initialLesson only seeds the list once; later changes to it don't matter here.
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [api]);

  const student = useMemo(() => students?.find((s) => s.id === studentId) ?? null, [students, studentId]);
  const lesson = useMemo(() => lessons?.find((l) => lessonIdOf(l) === lessonId) ?? null, [lessons, lessonId]);

  const lessonGroups = useMemo(() => {
    if (!lessons) return [];
    const me = getSession()?.id;
    const isMine = (l) => me && (l.createdById ?? l.CreatedById) === me;
    const mine = lessons.filter(isMine);
    const others = lessons.filter((l) => !isMine(l));
    if (!mine.length) return [{ label: null, items: others }];
    return [
      { label: "Your lessons", items: mine },
      { label: "Other lessons", items: others },
    ].filter((g) => g.items.length);
  }, [lessons]);

  const missing = [];
  if (!student) missing.push("choose a student");
  if (!lesson) missing.push("choose a lesson");
  if (!isPaired) missing.push("pair a robot");
  const ready = missing.length === 0;

  async function handleStart() {
    if (!ready || starting) return;
    setStarting(true);
    setStartError("");
    try {
      await api.startLessonSession(sessionId, lessonIdOf(lesson), student.id);
    } catch (err) {
      console.error("Failed to start lesson:", err);
      setStartError(
        `${robotCode ? `Robot ${robotCode}` : "The robot"} didn't accept the lesson. If it was restarted, unpair it and pair it again.`
      );
      setStarting(false);
      return;
    }
    navigate("/lesson-view", { state: { lesson, student, alreadyStarted: true } });
    if (onStarted) onStarted();
  }

  const studentPlaceholder =
    students === null ? "Loading students…" : students.length ? "Choose a student" : "No students yet";
  const lessonPlaceholder = lessons === null ? "Loading lessons…" : lessons.length ? "Choose a lesson" : "No lessons yet";

  return (
    <div className="space-y-5">
      {loadError && (
        <p role="alert" className="rounded-md bg-red-50 px-3 py-2 text-sm text-red-700">
          {loadError}
        </p>
      )}

      <div className={layout === "card" ? "grid gap-4 md:grid-cols-3" : "space-y-4"}>
        <div>
          <label htmlFor={studentSelectId} className={LABEL}>
            Student
          </label>
          <select
            id={studentSelectId}
            value={student ? studentId : ""}
            onChange={(e) => {
              setStudentId(e.target.value);
              setStartError("");
            }}
            data-autofocus={autofocus === "student" ? "" : undefined}
            className={`mt-1 ${CONTROL}`}
          >
            <option value="">{studentPlaceholder}</option>
            {(students || []).map((s) => (
              <option key={s.id} value={s.id}>
                {s.fullName}
              </option>
            ))}
          </select>
        </div>

        <div>
          <label htmlFor={lessonSelectId} className={LABEL}>
            Lesson
          </label>
          <select
            id={lessonSelectId}
            value={lesson ? lessonId : ""}
            onChange={(e) => {
              setLessonId(e.target.value);
              setStartError("");
            }}
            data-autofocus={autofocus === "lesson" ? "" : undefined}
            className={`mt-1 ${CONTROL}`}
          >
            <option value="">{lessonPlaceholder}</option>
            {lessonGroups.map((group) => {
              const options = group.items.map((l) => (
                <option key={lessonIdOf(l)} value={lessonIdOf(l)}>
                  {lessonTitleOf(l)}
                </option>
              ));
              return group.label ? (
                <optgroup key={group.label} label={group.label}>
                  {options}
                </optgroup>
              ) : (
                options
              );
            })}
          </select>
        </div>

        <RobotField />
      </div>

      {startError && (
        <p role="alert" className="rounded-md bg-red-50 px-3 py-2 text-sm text-red-700">
          {startError}
        </p>
      )}

      <div className="flex flex-wrap items-center justify-end gap-3">
        <p className="mr-auto text-sm text-gray-600" aria-live="polite">
          {ready ? "" : `To start, ${toSentence(missing)}.`}
        </p>
        {onCancel && (
          <button type="button" onClick={onCancel} className={SECONDARY}>
            Cancel
          </button>
        )}
        <button
          type="button"
          onClick={handleStart}
          disabled={!ready || starting}
          data-autofocus={autofocus === "start" ? "" : undefined}
          className={PRIMARY}
        >
          {starting ? "Starting…" : "Start lesson"}
        </button>
      </div>
    </div>
  );
}

export function StartLessonCard(props) {
  const headingId = useId();
  return (
    <section aria-labelledby={headingId} className="rounded-lg border border-gray-200 bg-white p-5">
      <h2 id={headingId} className="text-base font-semibold text-gray-900">
        Start a lesson
      </h2>
      <p className="mt-1 text-sm text-gray-600">Choose a student and a lesson. Bloom checks the robot before anything starts.</p>
      <div className="mt-4">
        <StartLessonPanel layout="card" {...props} />
      </div>
    </section>
  );
}

export default function StartLessonDialog({ onClose, ...props }) {
  const id = useId();
  return (
    <Modal titleId={`${id}-title`} descriptionId={`${id}-desc`} onClose={onClose}>
      <div className="border-b border-gray-200 px-6 py-4">
        <h2 id={`${id}-title`} className="text-lg font-semibold text-gray-900">
          Start a lesson
        </h2>
        <p id={`${id}-desc`} className="mt-1 text-sm text-gray-600">
          Choose a student and a lesson, and make sure a robot is paired.
        </p>
      </div>
      <div className="px-6 py-5">
        <StartLessonPanel layout="dialog" onCancel={onClose} onStarted={onClose} {...props} />
      </div>
    </Modal>
  );
}
