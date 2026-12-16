// The task view reads the conversation queue directly. It never starts a model turn.
window.openDeliveryTasks = ({ panel, refreshSession, session, request, receipt }) => {
  const toggle = panel.querySelector("#od-tasks-toggle");
  const view = panel.querySelector("#od-tasks");
  if (!toggle || !view) return;
  const list = view.querySelector(".od-tasks-list");
  const feedback = view.querySelector(".od-tasks-feedback");
  const reload = view.querySelector(".od-tasks-toolbar button");
  const words = {
    tasks: ["任务", "Tasks"], chat: ["返回对话", "Chat"], refresh: ["刷新", "Refresh"],
    heading: ["当前对话 · 北京时间", "This chat · UTC+8"], empty: ["本对话暂无任务", "No tasks in this chat"],
    scheduled: ["已预约", "Scheduled"], running: ["执行中", "Running"], queued: ["排队中", "Queued"],
    completed: ["已完成", "Completed"], cancelled: ["已取消", "Cancelled"], failed: ["失败", "Failed"],
    edit: ["改期", "Reschedule"], cancel: ["取消预约", "Cancel booking"], save: ["保存", "Save"],
    discard: ["返回", "Back"], confirm: ["确定取消这项预约？", "Cancel this reservation?"],
    time: ["新时间（北京时间）", "New time (UTC+8)"], invalid: ["请选择未来时间", "Choose a future time"],
    loading: ["正在读取任务…", "Loading tasks…"], previous: ["上一页", "Previous"], next: ["下一页", "Next"],
    startup_sim: ["上线", "Start"], shutdown_sim: ["下线", "Shut down"], stop_task: ["停止任务", "Stop task"],
    steps: ["步骤", "Steps"], retry: ["操作未完成，请刷新后重试。", "Could not update. Refresh and try again."],
  };
  const t = key => words[key]?.[window.OpenDeliveryI18n?.locale === "en" ? 1 : 0] || key;
  const element = (tag, text, cls) => {
    const el = document.createElement(tag);
    if (text) el.textContent = text;
    if (cls) el.className = cls;
    return el;
  };
  const button = (label, click, cls) => {
    const el = element("button", label, cls);
    el.type = "button";
    el.addEventListener("click", click);
    return el;
  };
  let offset = 0, version = 0, editing = false, saving = false, last = "", timer;
  function labels() {
    toggle.textContent = t(view.hidden ? "tasks" : "chat");
    toggle.setAttribute("aria-expanded", String(!view.hidden));
    view.querySelector("strong").textContent = t("heading");
    reload.textContent = t("refresh");
  }
  function close() {
    clearInterval(timer);
    version++;
    view.hidden = true;
    panel.classList.remove("show-tasks");
    list.replaceChildren();
    feedback.textContent = "";
    offset = 0;
    last = "";
    editing = saving = false;
    labels();
  }
  async function change(job, action, run_at) {
    if (saving) return;
    const id = session(), ticket = ++version;
    saving = true;
    list.inert = true;
    try {
      const result = await request({ action, run_at, job_id: job.job_id, robot_id: job.robot_id, revision: job.revision });
      if (session() !== id) return;
      receipt(result.reply);
      if (ticket === version) feedback.textContent = result.reply;
    } catch (err) {
      if (ticket === version) feedback.textContent = t("retry") + " " + err.message;
    } finally {
      if (ticket === version) {
        list.inert = editing = saving = false;
        last = "";
        refresh();
      }
    }
  }
  function edit(job, row) {
    version++;
    editing = true;
    feedback.textContent = "";
    const input = element("input");
    input.type = "datetime-local";
    input.value = job.run_at.slice(0, 16);
    input.setAttribute("aria-label", t("time"));
    row.replaceChildren(input, button(t("save"), () => {
      const when = input.value + "+08:00";
      if (!input.value || !(Date.parse(when) > Date.now())) {
        feedback.textContent = t("invalid");
        return;
      }
      change(job, "reschedule", when);
    }), button(t("discard"), () => { editing = false; last = ""; refresh(); }));
    input.focus();
  }
  function card(job) {
    const item = element("article", "", "od-job");
    const head = element("div", "", "od-job-head");
    head.append(element("b", job.robot_id), element("span", t(job.status), "od-state " + job.status));
    item.append(head);
    const route = job.route.map((part, i) => job.floors[i] ? job.floors[i] + " / " + part : t(part));
    item.append(element("div", route.join(" → "), "od-route"));
    const when = job.run_at ? job.run_at.slice(0, 16).replace("T", " ") + " · " : "";
    item.append(element("small", when + t("steps") + " " + job.steps_done + "/" + job.steps_total));
    if (job.progress) item.append(element("p", job.progress));
    if (job.status === "scheduled") {
      const buttons = element("div", "", "od-job-actions");
      buttons.append(button(t("edit"), () => edit(job, buttons)), button(t("cancel"), () => {
        if (window.confirm(t("confirm") + "\n" + job.robot_id + " · " + when.slice(0, 16))) change(job, "cancel");
      }, "od-cancel"));
      item.append(buttons);
    }
    return item;
  }
  async function refresh() {
    if (view.hidden || editing || saving || document.hidden) return;
    const ticket = ++version, id = session();
    try {
      const result = await request({ action: "list", offset });
      if (ticket !== version || id !== session()) return;
      const signature = JSON.stringify([offset, result]);
      if (feedback.textContent === t("loading") || feedback.dataset.error) feedback.textContent = "";
      delete feedback.dataset.error;
      if (last === signature) return;
      last = signature;
      const items = result.items.map(card);
      if (!items.length) items.push(element("p", t("empty")));
      const pages = element("div", "", "od-job-actions");
      const go = delta => { offset += delta; list.scrollTop = 0; refresh(); };
      if (offset) pages.append(button(t("previous"), () => go(-20)));
      if (result.more) pages.append(button(t("next"), () => go(20)));
      list.replaceChildren(...items, pages);
    } catch (err) {
      if (ticket === version) {
        feedback.textContent = err.message;
        feedback.dataset.error = "true";
      }
    }
  }
  toggle.hidden = false;
  labels();
  toggle.addEventListener("click", async () => {
    if (!view.hidden) return close();
    view.hidden = false;
    panel.classList.add("show-tasks");
    list.inert = false;
    labels();
    feedback.textContent = t("loading");
    await refreshSession().catch(() => {});
    if (view.hidden) return;
    refresh();
    timer = setInterval(refresh, 5000);
  });
  reload.addEventListener("click", () => { if (!saving) { editing = false; last = ""; feedback.textContent = ""; refresh(); } });
  document.addEventListener("openDelivery:languagechange", () => { labels(); last = ""; refresh(); });
  return { close, refresh };
};
